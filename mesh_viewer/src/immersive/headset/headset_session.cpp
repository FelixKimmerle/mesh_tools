#include "headset_session.hpp"

#include "app/viewer_log.hpp"
#include "vulkan/context.hpp"
#include "vulkan/vk_check.hpp"

#define XR_USE_GRAPHICS_API_VULKAN
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

#include <SDL3/SDL_stdinc.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <format>
#include <span>
#include <sstream>
#include <utility>
#include <vector>

namespace mesh_tools::viewer::headset
{

namespace
{

std::string result_name(XrInstance instance, XrResult result)
{
    char name[XR_MAX_RESULT_STRING_SIZE] = {};
    if (instance == XR_NULL_HANDLE || XR_FAILED(xrResultToString(instance, result, name)))
    {
        return std::format("OpenXR error {}", static_cast<int>(result));
    }
    return name;
}

Eigen::Isometry3d to_pose(const XrPosef& p)
{
    Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
    out.linear() = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                       .normalized()
                       .toRotationMatrix();
    out.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
    return out;
}

XrPosef from_pose(const Eigen::Isometry3d& p)
{
    const Eigen::Quaternionf q = Eigen::Quaterniond(p.linear()).normalized().cast<float>();
    const Eigen::Vector3f at = p.translation().cast<float>();
    return {{q.x(), q.y(), q.z(), q.w()}, {at.x(), at.y(), at.z()}};
}

constexpr XrPosef identity_pose{{0.0f, 0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 0.0f}};
constexpr XrViewConfigurationType stereo = XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO;
constexpr XrSpaceLocationFlags pose_valid =
    XR_SPACE_LOCATION_ORIENTATION_VALID_BIT | XR_SPACE_LOCATION_POSITION_VALID_BIT;

template <size_t N> void copy_text(char (&to)[N], const std::string& from)
{
    std::memset(to, 0, N);
    std::memcpy(to, from.data(), std::min(from.size(), N - 1));
}

} // namespace

struct HeadsetRuntime::Impl
{
    XrInstance instance = XR_NULL_HANDLE;
    XrSystemId system = XR_NULL_SYSTEM_ID;
    HeadsetInfo info;
    bool other_rates = false; // XR_FB_display_refresh_rate

    ~Impl()
    {
        if (instance)
        {
            xrDestroyInstance(instance);
        }
    }
};

struct HeadsetSession::Impl
{
    Impl(const VulkanContext& context, std::unique_ptr<HeadsetRuntime> found)
        : ctx(context), runtime(std::move(found)), info(runtime->m->info), instance(runtime->m->instance),
          system(runtime->m->system)
    {
    }
    ~Impl();

    void check(XrResult result, const char* call) const
    {
        if (XR_SUCCEEDED(result))
        {
            return;
        }
        const std::string what = std::format("{}: {}", call, result_name(instance, result));
        if (result == XR_ERROR_INSTANCE_LOST || result == XR_ERROR_SESSION_LOST ||
            result == XR_ERROR_RUNTIME_UNAVAILABLE)
        {
            throw HeadsetLost(std::format("The connection to the headset was lost ({}).", what));
        }
        throw std::runtime_error(what);
    }
    void check_device() const;
    void create_session();
    void create_space();
    void create_actions();
    struct Eye;
    void create_images(float resolution);
    void create_images(Eye& eye, uint32_t width, uint32_t height);
    VkImageView next_image(Eye& eye);
    void destroy_images();
    void create_commands();
    void read_hands(XrTime time, HeadsetFrame& frame);
    void find_rates();
    void ask_for_rate();
    XrFrameState wait_and_begin();
    void end(XrTime time, bool show);

    const VulkanContext& ctx;
    std::unique_ptr<HeadsetRuntime> runtime;
    HeadsetInfo info;
    XrInstance instance = XR_NULL_HANDLE; // the runtime's
    XrSystemId system = XR_NULL_SYSTEM_ID;
    XrSession session = XR_NULL_HANDLE;
    XrSpace room = XR_NULL_HANDLE;
    XrSpace head = XR_NULL_HANDLE;
    XrSessionState state = XR_SESSION_STATE_UNKNOWN;
    bool running = false; // between xrBeginSession and xrEndSession
    bool lost = false;

    struct Eye
    {
        XrSwapchain swapchain = XR_NULL_HANDLE;
        std::vector<VkImageView> images;
        XrView view{XR_TYPE_VIEW};
    };
    std::array<Eye, 2> eyes;
    std::array<Eye, 2> inset; // (its images: from the first time on that one is shown)
    XrTime display_time = 0, last_time = 0;
    double waited = 0.0; // in end_frame()

    // The picture that the headset shows now, once there is one.
    std::array<XrCompositionLayerProjectionView, 2> shown{};
    bool has_shown = false;
    std::array<XrCompositionLayerQuad, 2> shown_inset{}; // over it, one for each eye
    bool has_inset = false;

    PFN_xrEnumerateDisplayRefreshRatesFB enumerate_rates = nullptr;
    PFN_xrRequestDisplayRefreshRateFB request_rate = nullptr;
    float wanted_rate = 0.0f;    // set_rate()
    float requested_rate = 0.0f; // from the headset, 0: none
    PictureRate rate;            // now

    XrActionSet actions = XR_NULL_HANDLE;
    std::array<XrPath, 2> hands{};
    std::array<XrPath, 2> with_two_buttons{}; // kinds of controllers (HandState::up_down)
    std::array<XrSpace, 2> grip_spaces{}, aim_spaces{};
    XrAction grip = XR_NULL_HANDLE, aim = XR_NULL_HANDLE, squeeze = XR_NULL_HANDLE, trigger = XR_NULL_HANDLE,
             stick = XR_NULL_HANDLE, primary = XR_NULL_HANDLE, secondary = XR_NULL_HANDLE, menu = XR_NULL_HANDLE,
             vibration = XR_NULL_HANDLE;

    struct Frame // in flight
    {
        VkCommandBuffer cb = VK_NULL_HANDLE;
        VkFence done = VK_NULL_HANDLE;
    };
    VkCommandPool pool = VK_NULL_HANDLE;
    std::array<Frame, 2> frames{};
    size_t frame_index = 0;
};

HeadsetSession::Impl::~Impl()
{
    ctx.wait_idle();
    destroy_images();
    if (session)
    {
        xrDestroySession(session); // (with its spaces)
    }
    if (actions)
    {
        xrDestroyActionSet(actions);
    }
    for (Frame& f : frames)
    {
        vkDestroyFence(ctx.device(), f.done, ctx.allocator());
    }
    vkDestroyCommandPool(ctx.device(), pool, ctx.allocator());
}

void HeadsetSession::Impl::destroy_images()
{
    has_shown = has_inset = false;
    for (std::array<Eye, 2>* both : {&eyes, &inset})
    {
        for (Eye& eye : *both)
        {
            for (const VkImageView view : std::exchange(eye.images, {}))
            {
                vkDestroyImageView(ctx.device(), view, ctx.allocator());
            }
            if (eye.swapchain)
            {
                xrDestroySwapchain(eye.swapchain);
            }
            eye.swapchain = XR_NULL_HANDLE;
        }
    }
}

HeadsetRuntime::HeadsetRuntime() : m(std::make_unique<Impl>())
{
}

HeadsetRuntime::~HeadsetRuntime() = default;

void HeadsetRuntime::keep_quiet()
{
    // The loader writes to the terminal on every failed attempt, and the application asks again and
    // again until there is a headset.
    SDL_setenv_unsafe("XR_LOADER_DEBUG", "none", /*overwrite=*/0);
}

std::unique_ptr<HeadsetRuntime> HeadsetRuntime::find()
{
    std::unique_ptr<HeadsetRuntime> out(new HeadsetRuntime);
    XrInstance& instance = out->m->instance;
    HeadsetInfo& info = out->m->info;
    using Reason = HeadsetUnavailable::Reason;
    uint32_t count = 0;
    XrResult result = xrEnumerateInstanceExtensionProperties(nullptr, 0, &count, nullptr);
    std::vector<XrExtensionProperties> available(count, {XR_TYPE_EXTENSION_PROPERTIES});
    if (XR_SUCCEEDED(result))
    {
        result = xrEnumerateInstanceExtensionProperties(nullptr, count, &count, available.data());
    }
    if (XR_FAILED(result))
    {
        throw HeadsetUnavailable(Reason::NoRuntime, "No OpenXR runtime is active on this computer.");
    }
    const auto has = [&](const char* name) {
        return std::any_of(available.begin(), available.end(),
                           [&](const XrExtensionProperties& e) { return std::strcmp(e.extensionName, name) == 0; });
    };
    if (!has(XR_KHR_VULKAN_ENABLE_EXTENSION_NAME))
    {
        throw HeadsetUnavailable(Reason::Unsuitable, "The OpenXR runtime does not support Vulkan.");
    }

    // (XR_KHR_vulkan_enable, not its second version: there the runtime creates the Vulkan device, which
    // has to exist before the headset here)
    std::vector<const char*> extensions{XR_KHR_VULKAN_ENABLE_EXTENSION_NAME};
    out->m->other_rates = has(XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME);
    if (out->m->other_rates)
    {
        extensions.push_back(XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME);
    }
    XrInstanceCreateInfo create{XR_TYPE_INSTANCE_CREATE_INFO};
    copy_text(create.applicationInfo.applicationName, "mesh_viewer");
    copy_text(create.applicationInfo.engineName, "mesh_tools");
    create.applicationInfo.apiVersion = XR_MAKE_VERSION(1, 0, 34);
    create.enabledExtensionCount = uint32_t(extensions.size());
    create.enabledExtensionNames = extensions.data();
    result = xrCreateInstance(&create, &instance);
    if (XR_FAILED(result))
    {
        instance = XR_NULL_HANDLE;
        throw HeadsetUnavailable(
            Reason::NoRuntime, std::format("The OpenXR runtime does not answer ({}).", result_name(instance, result)));
    }
    XrInstanceProperties runtime{XR_TYPE_INSTANCE_PROPERTIES};
    if (XR_SUCCEEDED(xrGetInstanceProperties(instance, &runtime)))
    {
        info.runtime = std::format("{} {}.{}.{}", runtime.runtimeName, XR_VERSION_MAJOR(runtime.runtimeVersion),
                                   XR_VERSION_MINOR(runtime.runtimeVersion), XR_VERSION_PATCH(runtime.runtimeVersion));
    }

    XrSystemGetInfo get{XR_TYPE_SYSTEM_GET_INFO};
    get.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    result = xrGetSystem(instance, &get, &out->m->system);
    if (XR_FAILED(result))
    {
        throw HeadsetUnavailable(Reason::NoHeadset, std::format("{} is there, but sees no headset ({}).", info.runtime,
                                                                result_name(instance, result)));
    }
    XrSystemProperties system{XR_TYPE_SYSTEM_PROPERTIES};
    if (XR_SUCCEEDED(xrGetSystemProperties(instance, out->m->system, &system)))
    {
        info.headset = system.systemName;
    }
    return out;
}

// The headset has to be connected to the graphics card this program draws with.
void HeadsetSession::Impl::check_device() const
{
    using Reason = HeadsetUnavailable::Reason;
    const auto function = [&]<typename Fn>(const char* name, Fn& fn) {
        check(xrGetInstanceProcAddr(instance, name, reinterpret_cast<PFN_xrVoidFunction*>(&fn)), name);
    };
    PFN_xrGetVulkanGraphicsRequirementsKHR get_requirements = nullptr;
    PFN_xrGetVulkanGraphicsDeviceKHR get_device = nullptr;
    PFN_xrGetVulkanDeviceExtensionsKHR get_extensions = nullptr;
    function("xrGetVulkanGraphicsRequirementsKHR", get_requirements);
    function("xrGetVulkanGraphicsDeviceKHR", get_device);
    function("xrGetVulkanDeviceExtensionsKHR", get_extensions);

    XrGraphicsRequirementsVulkanKHR requirements{XR_TYPE_GRAPHICS_REQUIREMENTS_VULKAN_KHR};
    check(get_requirements(instance, system, &requirements), "xrGetVulkanGraphicsRequirementsKHR"); // (required call)
    const XrVersion ours = XR_MAKE_VERSION(VK_API_VERSION_MAJOR(VulkanContext::api_version),
                                           VK_API_VERSION_MINOR(VulkanContext::api_version), 0);
    if (requirements.minApiVersionSupported > ours)
    {
        throw HeadsetUnavailable(Reason::Unsuitable,
                                 std::format("{} needs Vulkan {}.{}.", info.runtime,
                                             XR_VERSION_MAJOR(requirements.minApiVersionSupported),
                                             XR_VERSION_MINOR(requirements.minApiVersionSupported)));
    }

    VkPhysicalDevice device = VK_NULL_HANDLE;
    check(get_device(instance, system, ctx.instance(), &device), "xrGetVulkanGraphicsDeviceKHR");
    if (device != ctx.physical_device())
    {
        VkPhysicalDeviceProperties wanted{};
        vkGetPhysicalDeviceProperties(device, &wanted);
        throw HeadsetUnavailable(Reason::Unsuitable,
                                 std::format("The headset is connected to {}, but the viewer runs on {}. Start it with "
                                             "--device \"{}\".",
                                             wanted.deviceName, ctx.properties().deviceName, wanted.deviceName));
    }

    uint32_t length = 0;
    check(get_extensions(instance, system, 0, &length, nullptr), "xrGetVulkanDeviceExtensionsKHR");
    std::string names(length, '\0');
    check(get_extensions(instance, system, length, &length, names.data()), "xrGetVulkanDeviceExtensionsKHR");
    std::replace(names.begin(), names.end(), '\0', ' ');
    std::istringstream in(names);
    std::string missing;
    for (std::string name; in >> name;)
    {
        if (!ctx.has_device_extension(name))
        {
            missing += (missing.empty() ? "" : ", ") + name;
        }
    }
    if (!missing.empty())
    {
        // Not fatal by itself: it may be optional, or part of the Vulkan version.
        viewer_log.warning("{} asks for Vulkan extensions that are not enabled: {}", info.runtime, missing);
    }
}

void HeadsetSession::Impl::create_session()
{
    XrGraphicsBindingVulkanKHR binding{XR_TYPE_GRAPHICS_BINDING_VULKAN_KHR};
    binding.instance = ctx.instance();
    binding.physicalDevice = ctx.physical_device();
    binding.device = ctx.device();
    binding.queueFamilyIndex = ctx.queue_family();
    binding.queueIndex = 0;
    XrSessionCreateInfo create{XR_TYPE_SESSION_CREATE_INFO};
    create.next = &binding;
    create.systemId = system;
    check(xrCreateSession(instance, &create, &session), "xrCreateSession");
}

// (some runtimes know them only once the headset is there, or not at all)
void HeadsetSession::Impl::find_rates()
{
    if (!runtime->m->other_rates)
    {
        return;
    }
    if (!enumerate_rates)
    {
        const auto function = [&]<typename Fn>(const char* name, Fn& fn) {
            check(xrGetInstanceProcAddr(instance, name, reinterpret_cast<PFN_xrVoidFunction*>(&fn)), name);
        };
        function("xrEnumerateDisplayRefreshRatesFB", enumerate_rates);
        function("xrRequestDisplayRefreshRateFB", request_rate);
    }
    uint32_t count = 0;
    if (XR_FAILED(enumerate_rates(session, 0, &count, nullptr)) || count == 0)
    {
        return;
    }
    std::vector<float> rates(count);
    if (XR_SUCCEEDED(enumerate_rates(session, count, &count, rates.data())))
    {
        rates.resize(count);
        info.rates = std::move(rates);
    }
}

void HeadsetSession::Impl::ask_for_rate()
{
    // Without a choice there is at least the headset's own rate, and half of it.
    const float own[] = {rate.headset};
    const PictureRate chosen = nearest_rate(info.rates.empty() ? std::span<const float>(own) : info.rates, wanted_rate);
    rate.every = chosen.every;
    if (!info.rates.empty() && chosen.headset != requested_rate)
    {
        requested_rate = chosen.headset;
        if (const XrResult result = request_rate(session, chosen.headset); XR_FAILED(result))
        {
            viewer_log.warning("The headset does not want to show {:.0f} pictures per second: {}", chosen.headset,
                               result_name(instance, result));
        }
    }
}

void HeadsetSession::Impl::create_space()
{
    uint32_t count = 0;
    check(xrEnumerateReferenceSpaces(session, 0, &count, nullptr), "xrEnumerateReferenceSpaces");
    std::vector<XrReferenceSpaceType> types(count);
    check(xrEnumerateReferenceSpaces(session, count, &count, types.data()), "xrEnumerateReferenceSpaces");
    const bool stage = std::find(types.begin(), types.end(), XR_REFERENCE_SPACE_TYPE_STAGE) != types.end();

    XrReferenceSpaceCreateInfo create{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    create.poseInReferenceSpace = identity_pose;
    create.referenceSpaceType = stage ? XR_REFERENCE_SPACE_TYPE_STAGE : XR_REFERENCE_SPACE_TYPE_LOCAL;
    if (!stage)
    {
        create.poseInReferenceSpace.position.y = -1.3f; // no floor known: that of somebody sitting there
    }
    check(xrCreateReferenceSpace(session, &create, &room), "xrCreateReferenceSpace");
    create.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
    create.poseInReferenceSpace = identity_pose;
    check(xrCreateReferenceSpace(session, &create, &head), "xrCreateReferenceSpace");
}

void HeadsetSession::Impl::create_actions()
{
    const auto path = [&](const char* text) {
        XrPath p = XR_NULL_PATH;
        check(xrStringToPath(instance, text, &p), "xrStringToPath");
        return p;
    };
    hands = {path("/user/hand/left"), path("/user/hand/right")};

    XrActionSetCreateInfo set{XR_TYPE_ACTION_SET_CREATE_INFO};
    copy_text(set.actionSetName, "scene");
    copy_text(set.localizedActionSetName, "Scene");
    check(xrCreateActionSet(instance, &set, &actions), "xrCreateActionSet");
    const auto action = [&](XrAction& out, XrActionType type, const char* name, const char* label) {
        XrActionCreateInfo create{XR_TYPE_ACTION_CREATE_INFO};
        create.actionType = type;
        copy_text(create.actionName, name);
        copy_text(create.localizedActionName, label);
        create.countSubactionPaths = uint32_t(hands.size());
        create.subactionPaths = hands.data();
        check(xrCreateAction(actions, &create, &out), "xrCreateAction");
    };
    action(grip, XR_ACTION_TYPE_POSE_INPUT, "hand", "Hand");
    action(aim, XR_ACTION_TYPE_POSE_INPUT, "aim", "Pointing");
    action(squeeze, XR_ACTION_TYPE_FLOAT_INPUT, "hold_scene", "Hold the scene");
    action(trigger, XR_ACTION_TYPE_FLOAT_INPUT, "select", "Select, hold a part");
    action(stick, XR_ACTION_TYPE_VECTOR2F_INPUT, "move", "Fly / turn and enlarge");
    action(primary, XR_ACTION_TYPE_BOOLEAN_INPUT, "bring_back", "Scene in front of me / down");
    action(secondary, XR_ACTION_TYPE_BOOLEAN_INPUT, "undo", "Undo / up");
    action(menu, XR_ACTION_TYPE_BOOLEAN_INPUT, "menu", "Menu");
    action(vibration, XR_ACTION_TYPE_VIBRATION_OUTPUT, "vibration", "Vibration");

    struct Binding
    {
        XrAction action;
        const char* left;
        const char* right; // null: like `left`; empty: not on this hand
    };
    const auto suggest = [&](const char* profile, const std::vector<Binding>& bindings) {
        std::vector<XrActionSuggestedBinding> all;
        for (const Binding& b : bindings)
        {
            all.push_back({b.action, path((std::string("/user/hand/left") + b.left).c_str())});
            if (const std::string right = b.right ? b.right : b.left; !right.empty())
            {
                all.push_back({b.action, path(("/user/hand/right" + right).c_str())});
            }
        }
        XrInteractionProfileSuggestedBinding suggested{XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
        suggested.interactionProfile = path(profile);
        suggested.countSuggestedBindings = uint32_t(all.size());
        suggested.suggestedBindings = all.data();
        if (const XrResult result = xrSuggestInteractionProfileBindings(instance, &suggested); XR_FAILED(result))
        {
            viewer_log.warning("No bindings for {}: {}", profile, result_name(instance, result));
        }
    };
    with_two_buttons = {path("/interaction_profiles/oculus/touch_controller"),
                        path("/interaction_profiles/valve/index_controller")};
    const Binding hand{grip, "/input/grip/pose", nullptr}, point{aim, "/input/aim/pose", nullptr},
        buzz{vibration, "/output/haptic", nullptr};
    suggest("/interaction_profiles/oculus/touch_controller", {hand,
                                                              point,
                                                              buzz,
                                                              {squeeze, "/input/squeeze/value", nullptr},
                                                              {trigger, "/input/trigger/value", nullptr},
                                                              {stick, "/input/thumbstick", nullptr},
                                                              {primary, "/input/x/click", "/input/a/click"},
                                                              {secondary, "/input/y/click", "/input/b/click"},
                                                              {menu, "/input/menu/click", ""}});
    suggest("/interaction_profiles/valve/index_controller", {hand,
                                                             point,
                                                             buzz,
                                                             {squeeze, "/input/squeeze/value", nullptr},
                                                             {trigger, "/input/trigger/value", nullptr},
                                                             {stick, "/input/thumbstick", nullptr},
                                                             {primary, "/input/a/click", nullptr},
                                                             {secondary, "/input/b/click", nullptr},
                                                             {menu, "/input/thumbstick/click", nullptr}});
    suggest("/interaction_profiles/htc/vive_controller", {hand,
                                                          point,
                                                          buzz,
                                                          {squeeze, "/input/squeeze/click", nullptr},
                                                          {trigger, "/input/trigger/value", nullptr},
                                                          {stick, "/input/trackpad", nullptr},
                                                          {primary, "/input/trackpad/click", nullptr},
                                                          {menu, "/input/menu/click", nullptr}});
    suggest("/interaction_profiles/microsoft/motion_controller", {hand,
                                                                  point,
                                                                  buzz,
                                                                  {squeeze, "/input/squeeze/click", nullptr},
                                                                  {trigger, "/input/trigger/value", nullptr},
                                                                  {stick, "/input/thumbstick", nullptr},
                                                                  {primary, "/input/trackpad/click", nullptr},
                                                                  {secondary, "/input/thumbstick/click", nullptr},
                                                                  {menu, "/input/menu/click", nullptr}});
    suggest("/interaction_profiles/khr/simple_controller", {hand,
                                                            point,
                                                            buzz,
                                                            {squeeze, "/input/select/click", nullptr},
                                                            {trigger, "/input/select/click", nullptr}, // (for the menu)
                                                            {menu, "/input/menu/click", nullptr}});

    XrSessionActionSetsAttachInfo attach{XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attach.countActionSets = 1;
    attach.actionSets = &actions;
    check(xrAttachSessionActionSets(session, &attach), "xrAttachSessionActionSets");
    for (size_t i = 0; i < 2; ++i)
    {
        XrActionSpaceCreateInfo space{XR_TYPE_ACTION_SPACE_CREATE_INFO};
        space.subactionPath = hands[i];
        space.poseInActionSpace = identity_pose;
        space.action = grip;
        check(xrCreateActionSpace(session, &space, &grip_spaces[i]), "xrCreateActionSpace");
        space.action = aim;
        check(xrCreateActionSpace(session, &space, &aim_spaces[i]), "xrCreateActionSpace");
    }
}

void HeadsetSession::Impl::create_images(float resolution)
{
    uint32_t count = 0;
    check(xrEnumerateViewConfigurationViews(instance, system, stereo, 0, &count, nullptr),
          "xrEnumerateViewConfigurationViews");
    std::vector<XrViewConfigurationView> views(count, {XR_TYPE_VIEW_CONFIGURATION_VIEW});
    check(xrEnumerateViewConfigurationViews(instance, system, stereo, count, &count, views.data()),
          "xrEnumerateViewConfigurationViews");
    if (views.size() != eyes.size())
    {
        throw HeadsetUnavailable(HeadsetUnavailable::Reason::Unsuitable, "The headset has no stereo picture.");
    }
    info.recommended_width = views[0].recommendedImageRectWidth;
    info.recommended_height = views[0].recommendedImageRectHeight;
    // (if one side cannot get that large, the other does not, either: the pixels stay as they are)
    resolution = std::min({resolution, float(views[0].maxImageRectWidth) / float(std::max(info.recommended_width, 1u)),
                           float(views[0].maxImageRectHeight) / float(std::max(info.recommended_height, 1u))});
    const auto scaled = [&](uint32_t recommended, uint32_t largest) {
        return std::clamp(uint32_t(std::lround(float(recommended) * resolution / 4.0f)) * 4u, 64u, largest);
    };
    info.eye_width = scaled(info.recommended_width, views[0].maxImageRectWidth);
    info.eye_height = scaled(info.recommended_height, views[0].maxImageRectHeight);

    check(xrEnumerateSwapchainFormats(session, 0, &count, nullptr), "xrEnumerateSwapchainFormats");
    std::vector<int64_t> formats(count);
    check(xrEnumerateSwapchainFormats(session, count, &count, formats.data()), "xrEnumerateSwapchainFormats");
    if (std::find(formats.begin(), formats.end(), int64_t(format)) == formats.end())
    {
        throw HeadsetUnavailable(HeadsetUnavailable::Reason::Unsuitable, "The headset does not take sRGB images.");
    }
    for (Eye& eye : eyes)
    {
        create_images(eye, info.eye_width, info.eye_height);
    }
}

void HeadsetSession::Impl::create_images(Eye& eye, uint32_t width, uint32_t height)
{
    uint32_t count = 0;
    XrSwapchainCreateInfo create{XR_TYPE_SWAPCHAIN_CREATE_INFO};
    create.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT;
    create.format = format;
    create.sampleCount = 1;
    create.width = width;
    create.height = height;
    create.faceCount = 1;
    create.arraySize = 1;
    create.mipCount = 1;
    check(xrCreateSwapchain(session, &create, &eye.swapchain), "xrCreateSwapchain");
    check(xrEnumerateSwapchainImages(eye.swapchain, 0, &count, nullptr), "xrEnumerateSwapchainImages");
    std::vector<XrSwapchainImageVulkanKHR> images(count, {XR_TYPE_SWAPCHAIN_IMAGE_VULKAN_KHR});
    check(xrEnumerateSwapchainImages(eye.swapchain, count, &count,
                                     reinterpret_cast<XrSwapchainImageBaseHeader*>(images.data())),
          "xrEnumerateSwapchainImages");
    for (const XrSwapchainImageVulkanKHR& image : images)
    {
        VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        view.image = image.image;
        view.viewType = VK_IMAGE_VIEW_TYPE_2D;
        view.format = format;
        view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        VK_CHECK(vkCreateImageView(ctx.device(), &view, ctx.allocator(), &eye.images.emplace_back()));
    }
}

// Waits until the headset's software does not need it any more.
VkImageView HeadsetSession::Impl::next_image(Eye& eye)
{
    uint32_t index = 0;
    check(xrAcquireSwapchainImage(eye.swapchain, nullptr, &index), "xrAcquireSwapchainImage");
    XrSwapchainImageWaitInfo wait{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
    wait.timeout = XR_INFINITE_DURATION;
    check(xrWaitSwapchainImage(eye.swapchain, &wait), "xrWaitSwapchainImage");
    return eye.images[index];
}

void HeadsetSession::Impl::create_commands()
{
    VkCommandPoolCreateInfo pool_info{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    pool_info.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    pool_info.queueFamilyIndex = ctx.queue_family();
    VK_CHECK(vkCreateCommandPool(ctx.device(), &pool_info, ctx.allocator(), &pool));
    for (Frame& f : frames)
    {
        VkCommandBufferAllocateInfo allocate{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
        allocate.commandPool = pool;
        allocate.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        allocate.commandBufferCount = 1;
        VK_CHECK(vkAllocateCommandBuffers(ctx.device(), &allocate, &f.cb));
        VkFenceCreateInfo fence{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        fence.flags = VK_FENCE_CREATE_SIGNALED_BIT;
        VK_CHECK(vkCreateFence(ctx.device(), &fence, ctx.allocator(), &f.done));
    }
}

void HeadsetSession::Impl::read_hands(XrTime time, HeadsetFrame& frame)
{
    const XrActiveActionSet active{actions, XR_NULL_PATH};
    XrActionsSyncInfo sync{XR_TYPE_ACTIONS_SYNC_INFO};
    sync.countActiveActionSets = 1;
    sync.activeActionSets = &active;
    const XrResult synced = xrSyncActions(session, &sync);
    check(synced, "xrSyncActions");
    if (synced == XR_SESSION_NOT_FOCUSED)
    {
        return; // hands not tracked: they belong to the headset's menu
    }
    for (size_t i = 0; i < 2; ++i)
    {
        HandState& hand = frame.hands[i];
        XrActionStateGetInfo get{XR_TYPE_ACTION_STATE_GET_INFO};
        get.subactionPath = hands[i];
        const auto number = [&](XrAction action) {
            get.action = action;
            XrActionStateFloat value{XR_TYPE_ACTION_STATE_FLOAT};
            check(xrGetActionStateFloat(session, &get, &value), "xrGetActionStateFloat");
            return value.isActive ? value.currentState : 0.0f;
        };
        const auto button = [&](XrAction action) {
            get.action = action;
            XrActionStateBoolean value{XR_TYPE_ACTION_STATE_BOOLEAN};
            check(xrGetActionStateBoolean(session, &get, &value), "xrGetActionStateBoolean");
            return value.isActive && value.currentState;
        };
        hand.squeeze = number(squeeze);
        hand.trigger = number(trigger);
        hand.primary = button(primary);
        hand.secondary = button(secondary);
        hand.menu = button(menu);
        XrInteractionProfileState kind{XR_TYPE_INTERACTION_PROFILE_STATE};
        check(xrGetCurrentInteractionProfile(session, hands[i], &kind), "xrGetCurrentInteractionProfile");
        hand.up_down = kind.interactionProfile != XR_NULL_PATH &&
                       std::find(with_two_buttons.begin(), with_two_buttons.end(), kind.interactionProfile) !=
                           with_two_buttons.end();
        get.action = stick;
        XrActionStateVector2f xy{XR_TYPE_ACTION_STATE_VECTOR2F};
        check(xrGetActionStateVector2f(session, &get, &xy), "xrGetActionStateVector2f");
        if (xy.isActive)
        {
            hand.stick = {xy.currentState.x, xy.currentState.y};
        }

        XrSpaceLocation at_grip{XR_TYPE_SPACE_LOCATION}, at_aim{XR_TYPE_SPACE_LOCATION};
        check(xrLocateSpace(grip_spaces[i], room, time, &at_grip), "xrLocateSpace");
        check(xrLocateSpace(aim_spaces[i], room, time, &at_aim), "xrLocateSpace");
        hand.tracked = (at_grip.locationFlags & at_aim.locationFlags & pose_valid) == pose_valid;
        if (hand.tracked)
        {
            hand.grip = to_pose(at_grip.pose);
            hand.aim = to_pose(at_aim.pose);
        }
    }
}

HeadsetSession::HeadsetSession(const VulkanContext& ctx, std::unique_ptr<HeadsetRuntime> runtime, float resolution)
    : m(std::make_unique<Impl>(ctx, std::move(runtime)))
{
    m->check_device();
    m->create_session();
    m->find_rates();
    m->create_space();
    m->create_actions();
    m->create_images(resolution);
    m->create_commands();
}

HeadsetSession::~HeadsetSession() = default;

const HeadsetInfo& HeadsetSession::info() const
{
    return m->info;
}

void HeadsetSession::set_resolution(float resolution)
{
    m->ctx.wait_idle();
    m->destroy_images();
    m->create_images(resolution);
}

void HeadsetSession::set_rate(float wanted)
{
    m->wanted_rate = wanted;
}

PictureRate HeadsetSession::rate() const
{
    return m->rate;
}

double HeadsetSession::waited() const
{
    return m->waited;
}

HeadsetSession::State HeadsetSession::poll()
{
    for (;;)
    {
        XrEventDataBuffer event{XR_TYPE_EVENT_DATA_BUFFER};
        const XrResult result = xrPollEvent(m->instance, &event);
        m->check(result, "xrPollEvent");
        if (result == XR_EVENT_UNAVAILABLE)
        {
            break;
        }
        if (event.type == XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING)
        {
            m->lost = true;
        }
        if (event.type != XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED)
        {
            continue;
        }
        const auto& changed = reinterpret_cast<const XrEventDataSessionStateChanged&>(event);
        m->state = changed.state;
        switch (changed.state)
        {
        case XR_SESSION_STATE_READY: {
            XrSessionBeginInfo begin{XR_TYPE_SESSION_BEGIN_INFO};
            begin.primaryViewConfigurationType = stereo;
            m->check(xrBeginSession(m->session, &begin), "xrBeginSession");
            m->running = true;
            m->find_rates();
            m->requested_rate = 0.0f; // it may have forgotten
            break;
        }
        case XR_SESSION_STATE_STOPPING:
            m->running = false;
            m->check(xrEndSession(m->session), "xrEndSession");
            break;
        default:
            break;
        }
    }
    if (m->lost || m->state == XR_SESSION_STATE_LOSS_PENDING)
    {
        return State::Lost;
    }
    switch (m->state)
    {
    case XR_SESSION_STATE_EXITING:
        return State::Ended;
    case XR_SESSION_STATE_VISIBLE:
        return State::Visible;
    case XR_SESSION_STATE_FOCUSED:
        return State::Active;
    default:
        return State::Idle;
    }
}

bool HeadsetSession::running() const
{
    return m->running;
}

XrFrameState HeadsetSession::Impl::wait_and_begin()
{
    XrFrameState state{XR_TYPE_FRAME_STATE};
    check(xrWaitFrame(session, nullptr, &state), "xrWaitFrame");
    check(xrBeginFrame(session, nullptr), "xrBeginFrame");
    if (state.predictedDisplayPeriod > 0)
    {
        rate.headset = float(1e9 / double(state.predictedDisplayPeriod));
    }
    return state;
}

// `show`: the picture in `shown`, else nothing.
void HeadsetSession::Impl::end(XrTime time, bool show)
{
    XrCompositionLayerProjection layer{XR_TYPE_COMPOSITION_LAYER_PROJECTION};
    layer.space = room;
    layer.viewCount = uint32_t(shown.size());
    layer.views = shown.data();
    const std::array layers{reinterpret_cast<const XrCompositionLayerBaseHeader*>(&layer),
                            reinterpret_cast<const XrCompositionLayerBaseHeader*>(&shown_inset[0]),
                            reinterpret_cast<const XrCompositionLayerBaseHeader*>(&shown_inset[1])};
    XrFrameEndInfo end{XR_TYPE_FRAME_END_INFO};
    end.displayTime = time;
    end.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    end.layerCount = !show ? 0 : has_inset ? uint32_t(layers.size()) : 1;
    end.layers = show ? layers.data() : nullptr;
    check(xrEndFrame(session, &end), "xrEndFrame");
}

std::optional<HeadsetFrame> HeadsetSession::begin_frame()
{
    if (!m->running)
    {
        return std::nullopt;
    }
    m->ask_for_rate();
    for (int i = 1; i < m->rate.every && m->has_shown; ++i)
    {
        // The last picture once more. The headset fits it to where the head is by then.
        const XrFrameState state = m->wait_and_begin();
        m->end(state.predictedDisplayTime, state.shouldRender);
    }
    const XrFrameState state = m->wait_and_begin();

    HeadsetFrame frame;
    m->display_time = state.predictedDisplayTime;
    frame.dt = m->last_time > 0 ? std::clamp(1e-9 * double(m->display_time - m->last_time), 0.0, 0.1) : 0.0;
    m->last_time = m->display_time;
    frame.period = 1e-9 * double(state.predictedDisplayPeriod) * m->rate.every;
    frame.late = frame.dt > frame.period + 0.5e-9 * double(state.predictedDisplayPeriod);
    frame.draw = state.shouldRender;

    XrSpaceLocation head{XR_TYPE_SPACE_LOCATION};
    m->check(xrLocateSpace(m->head, m->room, m->display_time, &head), "xrLocateSpace");
    XrViewLocateInfo locate{XR_TYPE_VIEW_LOCATE_INFO};
    locate.viewConfigurationType = stereo;
    locate.displayTime = m->display_time;
    locate.space = m->room;
    XrViewState view_state{XR_TYPE_VIEW_STATE};
    std::array<XrView, 2> views{XrView{XR_TYPE_VIEW}, XrView{XR_TYPE_VIEW}};
    uint32_t count = 0;
    m->check(xrLocateViews(m->session, &locate, &view_state, uint32_t(views.size()), &count, views.data()),
             "xrLocateViews");
    constexpr XrViewStateFlags views_valid = XR_VIEW_STATE_ORIENTATION_VALID_BIT | XR_VIEW_STATE_POSITION_VALID_BIT;
    frame.valid =
        (head.locationFlags & pose_valid) == pose_valid && (view_state.viewStateFlags & views_valid) == views_valid;
    if (frame.valid)
    {
        frame.head = to_pose(head.pose);
        for (size_t i = 0; i < 2; ++i)
        {
            const XrFovf& fov = views[i].fov;
            const float left = std::tan(fov.angleLeft), right = std::tan(fov.angleRight);
            const float up = std::tan(fov.angleUp), down = std::tan(fov.angleDown);
            frame.eyes[i].pose = to_pose(views[i].pose);
            frame.eyes[i].center = {0.5f * (left + right), 0.5f * (up + down)};
            frame.eyes[i].half = {0.5f * (right - left), 0.5f * (up - down)};
            m->eyes[i].view = views[i];
        }
    }
    m->read_hands(m->display_time, frame);
    return frame;
}

void HeadsetSession::end_frame(const HeadsetFrame& frame, VkExtent2D size, const Record& record, const Inset* inset)
{
    size = {std::min(size.width, m->info.eye_width), std::min(size.height, m->info.eye_height)};
    m->waited = 0.0;
    m->has_shown = frame.draw && frame.valid;
    m->has_inset = m->has_shown && inset;
    if (m->has_shown)
    {
        const auto start = std::chrono::steady_clock::now();
        Targets targets{}, inset_targets{};
        for (size_t i = 0; i < 2; ++i)
        {
            targets[i] = m->next_image(m->eyes[i]);
            if (m->has_inset)
            {
                Impl::Eye& eye = m->inset[i];
                if (!eye.swapchain)
                {
                    m->create_images(eye, m->info.recommended_width, m->info.recommended_height);
                }
                inset_targets[i] = m->next_image(eye);
            }
        }

        Impl::Frame& f = m->frames[m->frame_index];
        m->frame_index = (m->frame_index + 1) % m->frames.size();
        VK_CHECK(vkWaitForFences(m->ctx.device(), 1, &f.done, VK_TRUE, UINT64_MAX));
        m->waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        VK_CHECK(vkResetFences(m->ctx.device(), 1, &f.done));
        VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
        begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        VK_CHECK(vkBeginCommandBuffer(f.cb, &begin));
        record(f.cb, targets);
        if (m->has_inset)
        {
            inset->record(f.cb, inset_targets);
        }
        VK_CHECK(vkEndCommandBuffer(f.cb));
        VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
        submit.commandBufferCount = 1;
        submit.pCommandBuffers = &f.cb;
        VK_CHECK(vkQueueSubmit(m->ctx.queue(), 1, &submit, f.done));

        for (size_t i = 0; i < 2; ++i)
        {
            m->check(xrReleaseSwapchainImage(m->eyes[i].swapchain, nullptr), "xrReleaseSwapchainImage");
            XrCompositionLayerProjectionView& view = m->shown[i];
            view = {XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW};
            view.pose = m->eyes[i].view.pose;
            view.fov = m->eyes[i].view.fov;
            view.subImage.swapchain = m->eyes[i].swapchain;
            view.subImage.imageRect = {{0, 0}, {int32_t(size.width), int32_t(size.height)}};
            if (m->has_inset)
            {
                m->check(xrReleaseSwapchainImage(m->inset[i].swapchain, nullptr), "xrReleaseSwapchainImage");
                // (Not a second projection layer with only this part of the view: Meta's runtime distorts that.)
                const PanelView& panel = inset->view;
                XrCompositionLayerQuad& over = m->shown_inset[i];
                over = {XR_TYPE_COMPOSITION_LAYER_QUAD};
                over.layerFlags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
                over.space = m->room;
                over.eyeVisibility = i == 0 ? XR_EYE_VISIBILITY_LEFT : XR_EYE_VISIBILITY_RIGHT;
                over.pose = from_pose(panel.pose);
                over.size = {float(panel.size.x()), float(panel.size.y())};
                over.subImage.swapchain = m->inset[i].swapchain;
                over.subImage.imageRect = {{0, 0}, {panel.pixels.x(), panel.pixels.y()}};
            }
        }
    }
    m->end(m->display_time, m->has_shown);
}

void HeadsetSession::vibrate(int hand, float strength, float seconds)
{
    XrHapticActionInfo target{XR_TYPE_HAPTIC_ACTION_INFO};
    target.action = m->vibration;
    target.subactionPath = m->hands[size_t(hand)];
    XrHapticVibration pulse{XR_TYPE_HAPTIC_VIBRATION};
    pulse.amplitude = std::clamp(strength, 0.0f, 1.0f);
    pulse.duration = XrDuration(double(seconds) * 1e9);
    pulse.frequency = XR_FREQUENCY_UNSPECIFIED;
    xrApplyHapticFeedback(m->session, &target,
                          reinterpret_cast<const XrHapticBaseHeader*>(&pulse)); // (not worth failing)
}

} // namespace mesh_tools::viewer::headset
