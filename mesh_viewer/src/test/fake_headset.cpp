#include "fake_headset.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <format>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <utility>

using Eigen::Isometry3d;

namespace
{

constexpr double eye_distance = 0.064;

struct Space
{
    XrReferenceSpaceType type = XR_REFERENCE_SPACE_TYPE_STAGE;
    uint64_t action = 0; // or the pose of a hand
    XrPath hand = XR_NULL_PATH;
    Isometry3d offset = Isometry3d::Identity();
};

struct Swapchain
{
    uint32_t width = 0, height = 0;
    std::vector<VkImage> images;
    std::vector<VkDeviceMemory> memory;
    std::optional<uint32_t> acquired;
    bool waited = false;
    uint32_t next = 0;
    std::optional<uint32_t> released; // the last one
};

// What the runtime remembers.
struct Runtime
{
    uint64_t last_handle = 0;
    uint64_t instance = 0, session = 0;
    bool asked_requirements = false, attached = false, running = false;
    XrSessionState state = XR_SESSION_STATE_UNKNOWN;
    std::deque<XrSessionState> changes;
    bool losing_instance = false;
    bool can_change_rate = false;       // the extension was asked for
    std::optional<float> rate_before;   // it has just been changed
    std::vector<std::string> paths{""}; // XrPath: the index
    std::map<uint64_t, XrActionType> actions;
    std::set<uint64_t> action_sets;
    std::map<uint64_t, std::vector<std::string>> bindings; // of the Touch controllers, by action
    std::map<uint64_t, Space> spaces;
    std::map<uint64_t, Swapchain> swapchains;
    XrGraphicsBindingVulkanKHR graphics{XR_TYPE_GRAPHICS_BINDING_VULKAN_KHR};
    bool waited = false, begun = false; // a frame
    int64_t time = 1'000'000'000;
    std::array<uint64_t, 2> shown{}; // swapchains of the last picture
    std::array<XrExtent2Di, 2> shown_size{};
    std::array<uint64_t, 2> inset{}; // the same of what was laid over it
    std::array<XrExtent2Di, 2> inset_size{};
};

FakeHeadset g_headset;
Runtime g_runtime;
std::mutex g_errors_mutex; // the search has its own thread
std::map<std::string, std::pair<XrResult, int>> g_errors;

template <typename Handle> Handle make_handle()
{
    return reinterpret_cast<Handle>(++g_runtime.last_handle);
}
template <typename Handle> uint64_t number(Handle handle)
{
    return reinterpret_cast<uint64_t>(handle);
}

XrResult wrong(const std::string& what, XrResult result = XR_ERROR_VALIDATION_FAILURE)
{
    g_headset.complaints.push_back(what);
    return result;
}

XrResult next_error(const char* function)
{
    const std::lock_guard lock(g_errors_mutex);
    const auto it = g_errors.find(function);
    if (it == g_errors.end())
    {
        return XR_SUCCESS;
    }
    const XrResult result = it->second.first;
    if (--it->second.second <= 0)
    {
        g_errors.erase(it);
    }
    return result;
}

// Fills a "how many are there, and which" pair of parameters.
template <typename T, typename Set>
XrResult give(uint32_t capacity, uint32_t* count, T* out, uint32_t available, Set&& set)
{
    *count = available;
    if (capacity == 0)
    {
        return XR_SUCCESS;
    }
    if (capacity < available)
    {
        return XR_ERROR_SIZE_INSUFFICIENT;
    }
    for (uint32_t i = 0; i < available; ++i)
    {
        set(out[i], i);
    }
    return XR_SUCCESS;
}

template <size_t N> void copy_text(char (&to)[N], const char* from)
{
    std::strncpy(to, from, N - 1);
    to[N - 1] = '\0';
}

XrFovf fov_of(uint32_t eye)
{
    return eye == 0 ? XrFovf{-0.9f, 0.7f, 0.75f, -0.8f} : XrFovf{-0.7f, 0.9f, 0.75f, -0.8f};
}

XrPosef to_xr(const Isometry3d& pose)
{
    const Eigen::Quaternionf q(pose.linear().cast<float>());
    const Eigen::Vector3f p = pose.translation().cast<float>();
    return {{q.x(), q.y(), q.z(), q.w()}, {p.x(), p.y(), p.z()}};
}
Isometry3d from_xr(const XrPosef& p)
{
    Isometry3d out = Isometry3d::Identity();
    out.linear() = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z)
                       .normalized()
                       .toRotationMatrix();
    out.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
    return out;
}

const std::string& path_text(XrPath path)
{
    return g_runtime.paths.at(path < g_runtime.paths.size() ? path : 0);
}

// Inputs and outputs of the controllers in the OpenXR specification (chapter 6.4, Interaction Profile Paths). A
// runtime refuses all bindings of a controller if one of them does not exist.
bool exists(const std::string& profile, const std::string& hand, const std::string& input)
{
    static const std::map<std::string, std::set<std::string>> both{
        {"khr/simple_controller", {"select/click", "menu/click"}},
        {"htc/vive_controller",
         {"system/click", "squeeze/click", "menu/click", "trigger/click", "trigger/value", "trackpad", "trackpad/x",
          "trackpad/y", "trackpad/click", "trackpad/touch"}},
        {"microsoft/motion_controller",
         {"menu/click", "squeeze/click", "trigger/value", "thumbstick", "thumbstick/x", "thumbstick/y",
          "thumbstick/click", "trackpad", "trackpad/x", "trackpad/y", "trackpad/click", "trackpad/touch"}},
        {"oculus/touch_controller",
         {"squeeze/value", "trigger/value", "trigger/touch", "thumbstick", "thumbstick/x", "thumbstick/y",
          "thumbstick/click", "thumbstick/touch", "thumbrest/touch"}},
        {"valve/index_controller",
         {"system/click",  "system/touch",   "a/click",          "a/touch",          "b/click",       "b/touch",
          "squeeze/value", "squeeze/force",  "trigger/click",    "trigger/value",    "trigger/touch", "thumbstick",
          "thumbstick/x",  "thumbstick/y",   "thumbstick/click", "thumbstick/touch", "trackpad",      "trackpad/x",
          "trackpad/y",    "trackpad/force", "trackpad/touch"}},
    };
    static const std::set<std::string> touch_left{"x/click", "x/touch", "y/click", "y/touch", "menu/click"},
        touch_right{"a/click", "a/touch", "b/click", "b/touch", "system/click"};
    if (input == "input/grip/pose" || input == "input/aim/pose" || input == "output/haptic")
    {
        return true;
    }
    const auto found = both.find(profile);
    if (found == both.end() || !input.starts_with("input/"))
    {
        return false;
    }
    const std::string name = input.substr(6);
    return found->second.contains(name) ||
           (profile == "oculus/touch_controller" && (hand == "left" ? touch_left : touch_right).contains(name));
}

// What the test holds the input at, of a pair of Touch controllers: up to two numbers.
Eigen::Vector2f input_value(const std::string& path)
{
    const size_t hand = path.starts_with("/user/hand/left/") ? 0 : 1;
    const std::string input = path.substr(std::strlen(hand == 0 ? "/user/hand/left/" : "/user/hand/right/"));
    const mesh_tools::viewer::headset::HandState& h = g_headset.hands[hand];
    const auto on = [](bool pressed) { return Eigen::Vector2f(pressed ? 1.0f : 0.0f, 0.0f); };
    if (input == "input/squeeze/value")
    {
        return {h.squeeze, 0.0f};
    }
    if (input == "input/trigger/value")
    {
        return {h.trigger, 0.0f};
    }
    if (input == "input/thumbstick")
    {
        return h.stick;
    }
    if (input == "input/thumbstick/click")
    {
        return on(h.stick_in);
    }
    if (input == "input/x/click" || input == "input/a/click")
    {
        return on(h.primary);
    }
    if (input == "input/y/click" || input == "input/b/click")
    {
        return on(h.secondary);
    }
    if (input == "input/menu/click")
    {
        return on(h.menu);
    }
    return Eigen::Vector2f::Zero();
}

// The value of an action for one hand; none: not bound there, or the controller is off.
std::optional<Eigen::Vector2f> action_value(const XrActionStateGetInfo& get)
{
    const std::string hand = path_text(get.subactionPath) + "/";
    const bool on = hand == "/user/hand/left/" ? g_headset.hands[0].tracked : g_headset.hands[1].tracked;
    std::optional<Eigen::Vector2f> out;
    for (const std::string& path : g_runtime.bindings[number(get.action)])
    {
        if (on && path.starts_with(hand))
        {
            out = input_value(path);
        }
    }
    return out;
}

std::optional<Isometry3d> pose_of(const Space& space)
{
    if (space.action)
    {
        const bool left = path_text(space.hand) == "/user/hand/left";
        const auto& hand = g_headset.hands[left ? 0 : 1];
        const auto& bound = g_runtime.bindings[space.action];
        const auto is = [&](const char* input) {
            return std::find(bound.begin(), bound.end(), path_text(space.hand) + input) != bound.end();
        };
        if (!g_headset.sees_room || !hand.tracked || (!is("/input/grip/pose") && !is("/input/aim/pose")))
        {
            return std::nullopt;
        }
        return (is("/input/grip/pose") ? hand.grip : hand.aim) * space.offset;
    }
    switch (space.type)
    {
    case XR_REFERENCE_SPACE_TYPE_VIEW:
        return g_headset.sees_room ? std::optional(g_headset.head * space.offset) : std::nullopt;
    case XR_REFERENCE_SPACE_TYPE_LOCAL: // where the head was at first
        return FakeHeadset::at(0.0, 1.6, 0.0) * space.offset;
    default:
        return space.offset;
    }
}

void destroy(Swapchain& chain)
{
    for (size_t i = 0; i < chain.images.size(); ++i)
    {
        vkDestroyImage(g_runtime.graphics.device, chain.images[i], nullptr);
        vkFreeMemory(g_runtime.graphics.device, chain.memory[i], nullptr);
    }
}

XrResult XRAPI_CALL requirements(XrInstance, XrSystemId, XrGraphicsRequirementsVulkanKHR* out)
{
    g_runtime.asked_requirements = true;
    out->minApiVersionSupported = XR_MAKE_VERSION(1, g_headset.least_vulkan_minor, 0);
    out->maxApiVersionSupported = XR_MAKE_VERSION(1, 1023, 0);
    return XR_SUCCESS;
}
XrResult XRAPI_CALL graphics_device(XrInstance, XrSystemId, VkInstance instance, VkPhysicalDevice* out)
{
    uint32_t count = 0;
    vkEnumeratePhysicalDevices(instance, &count, nullptr);
    std::vector<VkPhysicalDevice> all(count);
    vkEnumeratePhysicalDevices(instance, &count, all.data());
    for (const VkPhysicalDevice device : all)
    {
        VkPhysicalDeviceProperties properties{};
        vkGetPhysicalDeviceProperties(device, &properties);
        if (g_headset.gpu == properties.deviceName)
        {
            *out = device;
            return XR_SUCCESS;
        }
    }
    return wrong("no such graphics card: " + g_headset.gpu, XR_ERROR_RUNTIME_FAILURE);
}
XrResult XRAPI_CALL device_extensions(XrInstance, XrSystemId, uint32_t capacity, uint32_t* count, char* out)
{
    return give(capacity, count, out, 1, [](char& c, uint32_t) { c = '\0'; }); // needs none
}

XrResult XRAPI_CALL enumerate_rates(XrSession session, uint32_t capacity, uint32_t* count, float* out)
{
    if (number(session) != g_runtime.session)
    {
        return wrong("xrEnumerateDisplayRefreshRatesFB: not a session", XR_ERROR_HANDLE_INVALID);
    }
    return give(capacity, count, out, uint32_t(g_headset.rates.size()),
                [](float& rate, uint32_t i) { rate = g_headset.rates[i]; });
}
XrResult XRAPI_CALL request_rate(XrSession session, float rate)
{
    if (number(session) != g_runtime.session)
    {
        return wrong("xrRequestDisplayRefreshRateFB: not a session", XR_ERROR_HANDLE_INVALID);
    }
    if (rate != 0.0f && std::find(g_headset.rates.begin(), g_headset.rates.end(), rate) == g_headset.rates.end())
    {
        return wrong("xrRequestDisplayRefreshRateFB: not one of them", XR_ERROR_DISPLAY_REFRESH_RATE_UNSUPPORTED_FB);
    }
    g_headset.requested_rates.push_back(rate);
    g_runtime.rate_before = float(g_headset.rate);
    g_headset.rate = rate == 0.0f ? g_headset.rates.front() : rate;
    return XR_SUCCESS;
}

} // namespace

FakeHeadset& fake_headset()
{
    return g_headset;
}

void FakeHeadset::change_state(XrSessionState state)
{
    g_runtime.changes.push_back(state);
}
void FakeHeadset::lose_instance()
{
    g_runtime.losing_instance = true;
}
void FakeHeadset::fail(const std::string& function, XrResult result, int times)
{
    const std::lock_guard lock(g_errors_mutex);
    g_errors[function] = {result, times};
}

mesh_tools::viewer::RgbaImage FakeHeadset::picture(const mesh_tools::viewer::VulkanContext& ctx, int eye,
                                                   bool over) const
{
    const auto it = g_runtime.swapchains.find((over ? g_runtime.inset : g_runtime.shown)[size_t(eye)]);
    if (it == g_runtime.swapchains.end() || !it->second.released)
    {
        return {};
    }
    const Swapchain& chain = it->second;
    const XrExtent2Di size = (over ? g_runtime.inset_size : g_runtime.shown_size)[size_t(eye)];
    return read_image(ctx, chain.images[*chain.released], uint32_t(size.width), uint32_t(size.height),
                      VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL);
}

mesh_tools::viewer::headset::EyeView FakeHeadset::eye_view(int eye) const
{
    const XrFovf fov = fov_of(uint32_t(eye));
    const float left = std::tan(fov.angleLeft), right = std::tan(fov.angleRight);
    const float up = std::tan(fov.angleUp), down = std::tan(fov.angleDown);
    mesh_tools::viewer::headset::EyeView view;
    view.pose = head * at((eye == 0 ? -0.5 : 0.5) * eye_distance, 0.0, 0.0);
    view.center = {0.5f * (left + right), 0.5f * (up + down)};
    view.half = {0.5f * (right - left), 0.5f * (up - down)};
    return view;
}

size_t FakeHeadset::open_objects() const
{
    const Runtime& r = g_runtime;
    return (r.instance ? 1 : 0) + (r.session ? 1 : 0) + r.action_sets.size() + r.swapchains.size();
}

void FakeHeadset::reset()
{
    g_runtime = {};
    {
        const std::lock_guard lock(g_errors_mutex);
        g_errors.clear();
    }
    installed = connected = vulkan = true;
    least_vulkan_minor = 0;
    width = 256;
    height = 272;
    rate = 72.0;
    wait = nullptr;
    rates.clear();
    halves = false;
    requested_rates.clear();
    srgb = knows_floor = worn = sees_room = true;
    head = at(0.0, 1.6, 0.0);
    hands = {};
    complaints.clear();
    sessions = frames = pictures = drawings = 0;
    vibration = {};
}

// =============================================================================
// The functions of the OpenXR loader (those the viewer calls)
// =============================================================================

#define MAY_FAIL()                                                                                                     \
    if (const XrResult result = next_error(__func__); XR_FAILED(result))                                               \
    {                                                                                                                  \
        return result;                                                                                                 \
    }
#define EXPECT_TYPE(pointer, wanted)                                                                                   \
    if ((pointer)->type != (wanted))                                                                                   \
    {                                                                                                                  \
        return wrong(std::string(__func__) + ": the type of " #pointer " is not " #wanted);                            \
    }

extern "C"
{

    XRAPI_ATTR XrResult XRAPI_CALL xrEnumerateInstanceExtensionProperties(const char*, uint32_t capacity,
                                                                          uint32_t* count, XrExtensionProperties* out)
    {
        MAY_FAIL()
        if (!g_headset.installed)
        {
            return XR_ERROR_RUNTIME_UNAVAILABLE;
        }
        return give(capacity, count, out, g_headset.rates.empty() ? 1 : 2, [](XrExtensionProperties& e, uint32_t i) {
            copy_text(e.extensionName, i == 1             ? XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME
                                       : g_headset.vulkan ? XR_KHR_VULKAN_ENABLE_EXTENSION_NAME
                                                          : "XR_KHR_opengl_enable");
        });
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrCreateInstance(const XrInstanceCreateInfo* info, XrInstance* out)
    {
        MAY_FAIL()
        EXPECT_TYPE(info, XR_TYPE_INSTANCE_CREATE_INFO)
        if (g_runtime.instance)
        {
            return wrong("xrCreateInstance: there is one already", XR_ERROR_LIMIT_REACHED);
        }
        g_runtime.can_change_rate = false;
        for (uint32_t i = 0; i < info->enabledExtensionCount; ++i)
        {
            const std::string name = info->enabledExtensionNames[i];
            const bool rates = name == XR_FB_DISPLAY_REFRESH_RATE_EXTENSION_NAME;
            if (rates ? g_headset.rates.empty() : name != XR_KHR_VULKAN_ENABLE_EXTENSION_NAME)
            {
                return wrong("xrCreateInstance: no " + name, XR_ERROR_EXTENSION_NOT_PRESENT);
            }
            g_runtime.can_change_rate |= rates;
        }
        *out = make_handle<XrInstance>();
        g_runtime.instance = number(*out);
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrDestroyInstance(XrInstance instance)
    {
        if (number(instance) != g_runtime.instance || g_runtime.session || !g_runtime.action_sets.empty())
        {
            wrong("xrDestroyInstance: something still uses it");
        }
        g_runtime.instance = 0;
        g_runtime.asked_requirements = false;
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrGetInstanceProperties(XrInstance, XrInstanceProperties* out)
    {
        EXPECT_TYPE(out, XR_TYPE_INSTANCE_PROPERTIES)
        copy_text(out->runtimeName, "Pretended");
        out->runtimeVersion = XR_MAKE_VERSION(1, 2, 3);
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrResultToString(XrInstance, XrResult value, char out[XR_MAX_RESULT_STRING_SIZE])
    {
        const char* name = nullptr;
        switch (value)
        {
        case XR_ERROR_SESSION_LOST:
            name = "XR_ERROR_SESSION_LOST";
            break;
        case XR_ERROR_INSTANCE_LOST:
            name = "XR_ERROR_INSTANCE_LOST";
            break;
        case XR_ERROR_RUNTIME_FAILURE:
            name = "XR_ERROR_RUNTIME_FAILURE";
            break;
        case XR_ERROR_FORM_FACTOR_UNAVAILABLE:
            name = "XR_ERROR_FORM_FACTOR_UNAVAILABLE";
            break;
        default:
            break;
        }
        const std::string text = name ? name : std::format("XR_UNKNOWN_FAILURE_{}", int(value));
        std::memcpy(out, text.c_str(), text.size() + 1);
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrGetSystem(XrInstance, const XrSystemGetInfo* info, XrSystemId* out)
    {
        MAY_FAIL()
        EXPECT_TYPE(info, XR_TYPE_SYSTEM_GET_INFO)
        if (!g_headset.connected)
        {
            return XR_ERROR_FORM_FACTOR_UNAVAILABLE;
        }
        *out = 1;
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrGetSystemProperties(XrInstance, XrSystemId, XrSystemProperties* out)
    {
        EXPECT_TYPE(out, XR_TYPE_SYSTEM_PROPERTIES)
        copy_text(out->systemName, "Test headset");
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrGetInstanceProcAddr(XrInstance, const char* name, PFN_xrVoidFunction* out)
    {
        const std::string wanted = name;
        if (wanted == "xrGetVulkanGraphicsRequirementsKHR")
        {
            *out = reinterpret_cast<PFN_xrVoidFunction>(&requirements);
        }
        else if (wanted == "xrGetVulkanGraphicsDeviceKHR")
        {
            *out = reinterpret_cast<PFN_xrVoidFunction>(&graphics_device);
        }
        else if (wanted == "xrGetVulkanDeviceExtensionsKHR")
        {
            *out = reinterpret_cast<PFN_xrVoidFunction>(&device_extensions);
        }
        else if (wanted == "xrEnumerateDisplayRefreshRatesFB" && g_runtime.can_change_rate)
        {
            *out = reinterpret_cast<PFN_xrVoidFunction>(&enumerate_rates);
        }
        else if (wanted == "xrRequestDisplayRefreshRateFB" && g_runtime.can_change_rate)
        {
            *out = reinterpret_cast<PFN_xrVoidFunction>(&request_rate);
        }
        else
        {
            return wrong("xrGetInstanceProcAddr: " + wanted, XR_ERROR_FUNCTION_UNSUPPORTED);
        }
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrCreateSession(XrInstance, const XrSessionCreateInfo* info, XrSession* out)
    {
        MAY_FAIL()
        EXPECT_TYPE(info, XR_TYPE_SESSION_CREATE_INFO)
        const auto* binding = static_cast<const XrGraphicsBindingVulkanKHR*>(info->next);
        EXPECT_TYPE(binding, XR_TYPE_GRAPHICS_BINDING_VULKAN_KHR)
        if (!g_runtime.asked_requirements)
        {
            return wrong("xrCreateSession before xrGetVulkanGraphicsRequirementsKHR",
                         XR_ERROR_GRAPHICS_REQUIREMENTS_CALL_MISSING);
        }
        if (g_runtime.session)
        {
            return wrong("xrCreateSession: there is one already", XR_ERROR_LIMIT_REACHED);
        }
        // Meta's runtime calls this one, and crashes if it is not there (see VulkanContext::create_device()).
        VkPhysicalDeviceProperties properties{};
        vkGetPhysicalDeviceProperties(binding->physicalDevice, &properties);
        if (properties.apiVersion >= VK_API_VERSION_1_2 && !vkGetDeviceProcAddr(binding->device, "vkWaitSemaphores"))
        {
            return wrong("xrCreateSession: the Vulkan device has no vkWaitSemaphores");
        }
        g_runtime.graphics = *binding;
        *out = make_handle<XrSession>();
        g_runtime.session = number(*out);
        g_runtime.running = g_runtime.waited = g_runtime.begun = g_runtime.attached = g_runtime.losing_instance = false;
        g_runtime.shown = g_runtime.inset = {};
        g_runtime.changes = {XR_SESSION_STATE_IDLE};
        if (g_headset.worn)
        {
            g_runtime.changes.push_back(XR_SESSION_STATE_READY);
        }
        ++g_headset.sessions;
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrDestroySession(XrSession session)
    {
        if (number(session) != g_runtime.session)
        {
            return wrong("xrDestroySession: not a session", XR_ERROR_HANDLE_INVALID);
        }
        for (auto& [handle, chain] : g_runtime.swapchains)
        {
            destroy(chain);
        }
        g_runtime.swapchains.clear();
        g_runtime.spaces.clear();
        g_runtime.session = 0;
        g_runtime.running = false;
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrEnumerateReferenceSpaces(XrSession, uint32_t capacity, uint32_t* count,
                                                              XrReferenceSpaceType* out)
    {
        static constexpr XrReferenceSpaceType all[] = {XR_REFERENCE_SPACE_TYPE_VIEW, XR_REFERENCE_SPACE_TYPE_LOCAL,
                                                       XR_REFERENCE_SPACE_TYPE_STAGE};
        return give(capacity, count, out, g_headset.knows_floor ? 3 : 2,
                    [](XrReferenceSpaceType& type, uint32_t i) { type = all[i]; });
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrCreateReferenceSpace(XrSession, const XrReferenceSpaceCreateInfo* info,
                                                          XrSpace* out)
    {
        MAY_FAIL()
        EXPECT_TYPE(info, XR_TYPE_REFERENCE_SPACE_CREATE_INFO)
        if (info->referenceSpaceType == XR_REFERENCE_SPACE_TYPE_STAGE && !g_headset.knows_floor)
        {
            return wrong("xrCreateReferenceSpace: no STAGE here", XR_ERROR_REFERENCE_SPACE_UNSUPPORTED);
        }
        *out = make_handle<XrSpace>();
        g_runtime.spaces[number(*out)] = {info->referenceSpaceType, 0, XR_NULL_PATH,
                                          from_xr(info->poseInReferenceSpace)};
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrStringToPath(XrInstance, const char* text, XrPath* out)
    {
        auto& paths = g_runtime.paths;
        const auto it = std::find(paths.begin(), paths.end(), text);
        *out = XrPath(it - paths.begin());
        if (it == paths.end())
        {
            paths.emplace_back(text);
        }
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrCreateActionSet(XrInstance, const XrActionSetCreateInfo* info, XrActionSet* out)
    {
        EXPECT_TYPE(info, XR_TYPE_ACTION_SET_CREATE_INFO)
        *out = make_handle<XrActionSet>();
        g_runtime.action_sets.insert(number(*out));
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrDestroyActionSet(XrActionSet set)
    {
        return g_runtime.action_sets.erase(number(set))
                   ? XR_SUCCESS
                   : wrong("xrDestroyActionSet: not a set", XR_ERROR_HANDLE_INVALID);
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrCreateAction(XrActionSet, const XrActionCreateInfo* info, XrAction* out)
    {
        EXPECT_TYPE(info, XR_TYPE_ACTION_CREATE_INFO)
        if (g_runtime.attached)
        {
            return wrong("xrCreateAction after xrAttachSessionActionSets", XR_ERROR_ACTIONSETS_ALREADY_ATTACHED);
        }
        *out = make_handle<XrAction>();
        g_runtime.actions[number(*out)] = info->actionType;
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrSuggestInteractionProfileBindings(XrInstance,
                                                                       const XrInteractionProfileSuggestedBinding* info)
    {
        EXPECT_TYPE(info, XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING)
        if (g_runtime.attached)
        {
            return wrong("xrSuggestInteractionProfileBindings after xrAttachSessionActionSets",
                         XR_ERROR_ACTIONSETS_ALREADY_ATTACHED);
        }
        const std::string profile = path_text(info->interactionProfile), start = "/interaction_profiles/";
        std::map<uint64_t, std::vector<std::string>> bindings;
        for (uint32_t i = 0; i < info->countSuggestedBindings; ++i)
        {
            const XrActionSuggestedBinding& b = info->suggestedBindings[i];
            const std::string path = path_text(b.binding);
            const std::string hand = path.starts_with("/user/hand/left/") ? "left" : "right";
            const std::string input =
                path.substr(std::min(path.size(), std::string("/user/hand//").size() + hand.size()));
            if (!profile.starts_with(start) || !exists(profile.substr(start.size()), hand, input))
            {
                return wrong(profile + " has no " + path, XR_ERROR_PATH_UNSUPPORTED);
            }
            bindings[number(b.action)].push_back(path);
        }
        if (profile == start + "oculus/touch_controller")
        {
            g_runtime.bindings = std::move(bindings);
        }
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrAttachSessionActionSets(XrSession, const XrSessionActionSetsAttachInfo* info)
    {
        EXPECT_TYPE(info, XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO)
        if (std::exchange(g_runtime.attached, true))
        {
            return wrong("xrAttachSessionActionSets twice", XR_ERROR_ACTIONSETS_ALREADY_ATTACHED);
        }
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrCreateActionSpace(XrSession, const XrActionSpaceCreateInfo* info, XrSpace* out)
    {
        EXPECT_TYPE(info, XR_TYPE_ACTION_SPACE_CREATE_INFO)
        const auto action = g_runtime.actions.find(number(info->action));
        if (action == g_runtime.actions.end() || action->second != XR_ACTION_TYPE_POSE_INPUT)
        {
            return wrong("xrCreateActionSpace: not a pose", XR_ERROR_ACTION_TYPE_MISMATCH);
        }
        *out = make_handle<XrSpace>();
        g_runtime.spaces[number(*out)] = {XR_REFERENCE_SPACE_TYPE_MAX_ENUM, action->first, info->subactionPath,
                                          from_xr(info->poseInActionSpace)};
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrEnumerateViewConfigurationViews(XrInstance, XrSystemId, XrViewConfigurationType,
                                                                     uint32_t capacity, uint32_t* count,
                                                                     XrViewConfigurationView* out)
    {
        return give(capacity, count, out, 2, [](XrViewConfigurationView& view, uint32_t) {
            view.recommendedImageRectWidth = g_headset.width;
            view.recommendedImageRectHeight = g_headset.height;
            view.maxImageRectWidth = view.maxImageRectHeight =
                std::max({1024u, 2 * g_headset.width, 2 * g_headset.height}); // (like most of them)
            view.recommendedSwapchainSampleCount = 1;
            view.maxSwapchainSampleCount = 4;
        });
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrEnumerateSwapchainFormats(XrSession, uint32_t capacity, uint32_t* count,
                                                               int64_t* out)
    {
        return give(capacity, count, out, 2, [](int64_t& format, uint32_t i) {
            format = i == 0           ? int64_t(VK_FORMAT_B8G8R8A8_SRGB)
                     : g_headset.srgb ? int64_t(VK_FORMAT_R8G8B8A8_SRGB)
                                      : int64_t(VK_FORMAT_R16G16B16A16_SFLOAT);
        });
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrCreateSwapchain(XrSession, const XrSwapchainCreateInfo* info, XrSwapchain* out)
    {
        MAY_FAIL()
        EXPECT_TYPE(info, XR_TYPE_SWAPCHAIN_CREATE_INFO)
        const XrGraphicsBindingVulkanKHR& vk = g_runtime.graphics;
        Swapchain chain;
        chain.width = info->width;
        chain.height = info->height;
        VkPhysicalDeviceMemoryProperties memory{};
        vkGetPhysicalDeviceMemoryProperties(vk.physicalDevice, &memory);
        for (int i = 0; i < 3; ++i)
        {
            VkImageCreateInfo create{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
#ifndef _WIN32
            // Shared with another program, like those of a real runtime: drivers do not compress them.
            VkExternalMemoryImageCreateInfo shared{VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_IMAGE_CREATE_INFO};
            shared.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
            create.pNext = vkGetMemoryFdKHR ? &shared : nullptr;
#endif
            create.imageType = VK_IMAGE_TYPE_2D;
            create.format = VkFormat(info->format);
            create.extent = {info->width, info->height, 1};
            create.mipLevels = info->mipCount;
            create.arrayLayers = info->arraySize;
            create.samples = VkSampleCountFlagBits(info->sampleCount);
            create.usage = VK_IMAGE_USAGE_TRANSFER_SRC_BIT; // (for picture())
            create.usage |=
                info->usageFlags & XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT ? VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT : 0;
            create.usage |=
                info->usageFlags & XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT ? VK_IMAGE_USAGE_TRANSFER_DST_BIT : 0;
            VkImage image = VK_NULL_HANDLE;
            VkDeviceMemory allocated = VK_NULL_HANDLE;
            if (vkCreateImage(vk.device, &create, nullptr, &image) != VK_SUCCESS)
            {
                destroy(chain);
                return XR_ERROR_RUNTIME_FAILURE;
            }
            VkMemoryRequirements needs{};
            vkGetImageMemoryRequirements(vk.device, image, &needs);
            VkMemoryAllocateInfo allocate{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
            allocate.allocationSize = needs.size;
            VkMemoryDedicatedAllocateInfo dedicated{VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO};
            dedicated.image = image;
            VkExportMemoryAllocateInfo exported{VK_STRUCTURE_TYPE_EXPORT_MEMORY_ALLOCATE_INFO};
            exported.pNext = &dedicated;
            exported.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
            allocate.pNext = create.pNext ? &exported : nullptr;
            while (!(needs.memoryTypeBits & (1u << allocate.memoryTypeIndex)) ||
                   !(memory.memoryTypes[allocate.memoryTypeIndex].propertyFlags & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT))
            {
                ++allocate.memoryTypeIndex;
            }
            vkAllocateMemory(vk.device, &allocate, nullptr, &allocated);
            vkBindImageMemory(vk.device, image, allocated, 0);
            chain.images.push_back(image);
            chain.memory.push_back(allocated);
        }
        *out = make_handle<XrSwapchain>();
        g_runtime.swapchains[number(*out)] = std::move(chain);
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrDestroySwapchain(XrSwapchain swapchain)
    {
        const auto it = g_runtime.swapchains.find(number(swapchain));
        if (it == g_runtime.swapchains.end())
        {
            return wrong("xrDestroySwapchain: not a swapchain", XR_ERROR_HANDLE_INVALID);
        }
        destroy(it->second);
        g_runtime.swapchains.erase(it);
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrEnumerateSwapchainImages(XrSwapchain swapchain, uint32_t capacity, uint32_t* count,
                                                              XrSwapchainImageBaseHeader* out)
    {
        const Swapchain& chain = g_runtime.swapchains.at(number(swapchain));
        return give(capacity, count, reinterpret_cast<XrSwapchainImageVulkanKHR*>(out), uint32_t(chain.images.size()),
                    [&](XrSwapchainImageVulkanKHR& image, uint32_t i) { image.image = chain.images[i]; });
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrPollEvent(XrInstance, XrEventDataBuffer* out)
    {
        MAY_FAIL()
        EXPECT_TYPE(out, XR_TYPE_EVENT_DATA_BUFFER)
        if (std::exchange(g_runtime.losing_instance, false))
        {
            out->type = XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING;
            return XR_SUCCESS;
        }
        if (const auto before = std::exchange(g_runtime.rate_before, std::nullopt))
        {
            auto& event = reinterpret_cast<XrEventDataDisplayRefreshRateChangedFB&>(*out);
            event = {XR_TYPE_EVENT_DATA_DISPLAY_REFRESH_RATE_CHANGED_FB, nullptr, *before, float(g_headset.rate)};
            return XR_SUCCESS;
        }
        if (g_runtime.changes.empty())
        {
            return XR_EVENT_UNAVAILABLE;
        }
        g_runtime.state = g_runtime.changes.front();
        g_runtime.changes.pop_front();
        auto& event = reinterpret_cast<XrEventDataSessionStateChanged&>(*out);
        event.type = XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED;
        event.next = nullptr;
        event.session = reinterpret_cast<XrSession>(g_runtime.session);
        event.state = g_runtime.state;
        event.time = g_runtime.time;
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrBeginSession(XrSession, const XrSessionBeginInfo* info)
    {
        MAY_FAIL()
        EXPECT_TYPE(info, XR_TYPE_SESSION_BEGIN_INFO)
        if (g_runtime.state != XR_SESSION_STATE_READY)
        {
            return wrong("xrBeginSession: not READY", XR_ERROR_SESSION_NOT_READY);
        }
        g_runtime.running = true;
        for (const XrSessionState next :
             {XR_SESSION_STATE_SYNCHRONIZED, XR_SESSION_STATE_VISIBLE, XR_SESSION_STATE_FOCUSED})
        {
            g_runtime.changes.push_back(next);
        }
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrEndSession(XrSession)
    {
        if (g_runtime.state != XR_SESSION_STATE_STOPPING)
        {
            return wrong("xrEndSession: not STOPPING", XR_ERROR_SESSION_NOT_STOPPING);
        }
        g_runtime.running = g_runtime.waited = g_runtime.begun = false;
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrWaitFrame(XrSession, const XrFrameWaitInfo*, XrFrameState* out)
    {
        MAY_FAIL()
        EXPECT_TYPE(out, XR_TYPE_FRAME_STATE)
        if (!g_runtime.running)
        {
            return wrong("xrWaitFrame: the session does not run", XR_ERROR_SESSION_NOT_RUNNING);
        }
        if (g_runtime.waited)
        {
            return wrong("xrWaitFrame twice", XR_ERROR_CALL_ORDER_INVALID); // (a real one would wait forever)
        }
        g_runtime.waited = true;
        if (g_headset.wait)
        {
            g_headset.wait();
        }
        const auto period = XrDuration(std::llround((g_headset.halves ? 2e9 : 1e9) / g_headset.rate));
        g_runtime.time += period;
        out->predictedDisplayTime = g_runtime.time;
        out->predictedDisplayPeriod = period;
        out->shouldRender = g_runtime.state == XR_SESSION_STATE_VISIBLE || g_runtime.state == XR_SESSION_STATE_FOCUSED;
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrBeginFrame(XrSession, const XrFrameBeginInfo*)
    {
        MAY_FAIL()
        if (!g_runtime.waited)
        {
            return wrong("xrBeginFrame without xrWaitFrame", XR_ERROR_CALL_ORDER_INVALID);
        }
        g_runtime.waited = false;
        g_runtime.begun = true;
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrLocateSpace(XrSpace space, XrSpace base, XrTime time, XrSpaceLocation* out)
    {
        MAY_FAIL()
        EXPECT_TYPE(out, XR_TYPE_SPACE_LOCATION)
        if (time <= 0)
        {
            return wrong("xrLocateSpace: at no time", XR_ERROR_TIME_INVALID);
        }
        const auto pose = pose_of(g_runtime.spaces.at(number(space))),
                   from = pose_of(g_runtime.spaces.at(number(base)));
        out->locationFlags = 0;
        if (pose && from)
        {
            out->locationFlags = XR_SPACE_LOCATION_ORIENTATION_VALID_BIT | XR_SPACE_LOCATION_POSITION_VALID_BIT;
            out->pose = to_xr(from->inverse() * *pose);
        }
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrLocateViews(XrSession, const XrViewLocateInfo* info, XrViewState* state,
                                                 uint32_t capacity, uint32_t* count, XrView* views)
    {
        MAY_FAIL()
        EXPECT_TYPE(info, XR_TYPE_VIEW_LOCATE_INFO)
        const auto from = pose_of(g_runtime.spaces.at(number(info->space)));
        state->viewStateFlags = 0;
        if (g_headset.sees_room && from)
        {
            state->viewStateFlags = XR_VIEW_STATE_ORIENTATION_VALID_BIT | XR_VIEW_STATE_POSITION_VALID_BIT;
        }
        return give(capacity, count, views, 2, [&](XrView& view, uint32_t i) {
            view.pose = to_xr((from ? from->inverse() : Isometry3d::Identity()) * g_headset.eye_view(int(i)).pose);
            view.fov = fov_of(i);
        });
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrSyncActions(XrSession, const XrActionsSyncInfo* info)
    {
        MAY_FAIL()
        EXPECT_TYPE(info, XR_TYPE_ACTIONS_SYNC_INFO)
        if (!g_runtime.attached)
        {
            return wrong("xrSyncActions without xrAttachSessionActionSets", XR_ERROR_ACTIONSET_NOT_ATTACHED);
        }
        return g_runtime.state == XR_SESSION_STATE_FOCUSED ? XR_SUCCESS : XR_SESSION_NOT_FOCUSED;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrGetActionStateFloat(XrSession, const XrActionStateGetInfo* info,
                                                         XrActionStateFloat* out)
    {
        EXPECT_TYPE(info, XR_TYPE_ACTION_STATE_GET_INFO)
        if (g_runtime.actions.at(number(info->action)) != XR_ACTION_TYPE_FLOAT_INPUT)
        {
            return wrong("xrGetActionStateFloat: not a number", XR_ERROR_ACTION_TYPE_MISMATCH);
        }
        const auto value = action_value(*info);
        out->isActive = value.has_value();
        out->currentState = value ? value->x() : 0.0f;
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrGetCurrentInteractionProfile(XrSession, XrPath hand,
                                                                  XrInteractionProfileState* out)
    {
        EXPECT_TYPE(out, XR_TYPE_INTERACTION_PROFILE_STATE)
        const std::string name = path_text(hand);
        if (!g_runtime.attached)
        {
            return wrong("xrGetCurrentInteractionProfile without xrAttachSessionActionSets",
                         XR_ERROR_ACTIONSET_NOT_ATTACHED);
        }
        if (name != "/user/hand/left" && name != "/user/hand/right")
        {
            return wrong("xrGetCurrentInteractionProfile: not a hand", XR_ERROR_PATH_UNSUPPORTED);
        }
        return xrStringToPath(XR_NULL_HANDLE, "/interaction_profiles/oculus/touch_controller",
                              &out->interactionProfile);
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrGetActionStateBoolean(XrSession, const XrActionStateGetInfo* info,
                                                           XrActionStateBoolean* out)
    {
        EXPECT_TYPE(info, XR_TYPE_ACTION_STATE_GET_INFO)
        if (g_runtime.actions.at(number(info->action)) != XR_ACTION_TYPE_BOOLEAN_INPUT)
        {
            return wrong("xrGetActionStateBoolean: not a button", XR_ERROR_ACTION_TYPE_MISMATCH);
        }
        const auto value = action_value(*info);
        out->isActive = value.has_value();
        out->currentState = value && value->x() > 0.5f;
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrGetActionStateVector2f(XrSession, const XrActionStateGetInfo* info,
                                                            XrActionStateVector2f* out)
    {
        EXPECT_TYPE(info, XR_TYPE_ACTION_STATE_GET_INFO)
        if (g_runtime.actions.at(number(info->action)) != XR_ACTION_TYPE_VECTOR2F_INPUT)
        {
            return wrong("xrGetActionStateVector2f: not a stick", XR_ERROR_ACTION_TYPE_MISMATCH);
        }
        const auto value = action_value(*info);
        out->isActive = value.has_value();
        out->currentState = value ? XrVector2f{value->x(), value->y()} : XrVector2f{};
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrAcquireSwapchainImage(XrSwapchain swapchain, const XrSwapchainImageAcquireInfo*,
                                                           uint32_t* index)
    {
        MAY_FAIL()
        Swapchain& chain = g_runtime.swapchains.at(number(swapchain));
        if (chain.acquired || !g_runtime.begun)
        {
            return wrong("xrAcquireSwapchainImage: not now", XR_ERROR_CALL_ORDER_INVALID);
        }
        chain.acquired = chain.next;
        chain.next = (chain.next + 1) % uint32_t(chain.images.size());
        chain.waited = false;
        *index = *chain.acquired;
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrWaitSwapchainImage(XrSwapchain swapchain, const XrSwapchainImageWaitInfo* info)
    {
        MAY_FAIL()
        EXPECT_TYPE(info, XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO)
        Swapchain& chain = g_runtime.swapchains.at(number(swapchain));
        if (!chain.acquired || chain.waited)
        {
            return wrong("xrWaitSwapchainImage: not now", XR_ERROR_CALL_ORDER_INVALID);
        }
        chain.waited = true;
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrReleaseSwapchainImage(XrSwapchain swapchain, const XrSwapchainImageReleaseInfo*)
    {
        MAY_FAIL()
        Swapchain& chain = g_runtime.swapchains.at(number(swapchain));
        if (!chain.acquired || !chain.waited)
        {
            return wrong("xrReleaseSwapchainImage: not now", XR_ERROR_CALL_ORDER_INVALID);
        }
        chain.released = std::exchange(chain.acquired, std::nullopt);
        ++g_headset.drawings;
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrEndFrame(XrSession, const XrFrameEndInfo* info)
    {
        MAY_FAIL()
        EXPECT_TYPE(info, XR_TYPE_FRAME_END_INFO)
        if (!std::exchange(g_runtime.begun, false))
        {
            return wrong("xrEndFrame without xrBeginFrame", XR_ERROR_CALL_ORDER_INVALID);
        }
        if (info->displayTime != g_runtime.time)
        {
            return wrong("xrEndFrame: for another time", XR_ERROR_TIME_INVALID);
        }
        ++g_headset.frames;
        g_runtime.inset = {};
        g_headset.quads = {};
        g_headset.pictures += info->layerCount > 0 ? 1 : 0;
        const auto finished = [](const XrSwapchainSubImage& image) {
            const auto it = g_runtime.swapchains.find(number(image.swapchain));
            if (it == g_runtime.swapchains.end() || !it->second.released || it->second.acquired)
            {
                return wrong("xrEndFrame: a picture that is not finished", XR_ERROR_LAYER_INVALID);
            }
            const XrRect2Di& part = image.imageRect;
            if (part.offset.x < 0 || part.offset.y < 0 || part.extent.width <= 0 || part.extent.height <= 0 ||
                uint32_t(part.offset.x + part.extent.width) > it->second.width ||
                uint32_t(part.offset.y + part.extent.height) > it->second.height)
            {
                return wrong("xrEndFrame: a part beside the picture", XR_ERROR_SWAPCHAIN_RECT_INVALID);
            }
            return XR_SUCCESS;
        };
        const auto turned = [](const XrQuaternionf& q) {
            return std::abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1.0f) < 0.01f;
        };
        for (uint32_t i = 0; i < info->layerCount; ++i)
        {
            const XrCompositionLayerBaseHeader* const base = info->layers[i];
            if ((i > 0) != (base->layerFlags == XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT))
            {
                return wrong("xrEndFrame: this layer hides the ones below", XR_ERROR_LAYER_INVALID);
            }
            if (i > 0)
            {
                // Rectangles, not parts of the view: Meta's runtime distorts those.
                const auto* quad = reinterpret_cast<const XrCompositionLayerQuad*>(base);
                EXPECT_TYPE(quad, XR_TYPE_COMPOSITION_LAYER_QUAD)
                if (const XrResult result = finished(quad->subImage); XR_FAILED(result))
                {
                    return result;
                }
                const auto from = pose_of(g_runtime.spaces.at(number(quad->space)));
                if (!turned(quad->pose.orientation) || quad->size.width <= 0.0f || quad->size.height <= 0.0f || !from)
                {
                    return wrong("xrEndFrame: not a rectangle in the room", XR_ERROR_POSE_INVALID);
                }
                for (size_t eye = 0; eye < 2; ++eye)
                {
                    if (quad->eyeVisibility == (eye == 0 ? XR_EYE_VISIBILITY_RIGHT : XR_EYE_VISIBILITY_LEFT))
                    {
                        continue;
                    }
                    Isometry3d pose = Isometry3d::Identity();
                    const XrQuaternionf& q = quad->pose.orientation;
                    pose.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
                    pose.translation() =
                        Eigen::Vector3d(quad->pose.position.x, quad->pose.position.y, quad->pose.position.z);
                    g_runtime.inset[eye] = number(quad->subImage.swapchain);
                    g_runtime.inset_size[eye] = quad->subImage.imageRect.extent;
                    g_headset.quads[eye] = {*from * pose, {quad->size.width, quad->size.height}};
                }
                continue;
            }
            const auto* layer = reinterpret_cast<const XrCompositionLayerProjection*>(base);
            EXPECT_TYPE(layer, XR_TYPE_COMPOSITION_LAYER_PROJECTION)
            for (uint32_t eye = 0; eye < layer->viewCount; ++eye)
            {
                const XrCompositionLayerProjectionView& view = layer->views[eye];
                if (const XrResult result = finished(view.subImage); XR_FAILED(result))
                {
                    return result;
                }
                if (!turned(view.pose.orientation) || view.fov.angleLeft >= view.fov.angleRight ||
                    view.fov.angleDown >= view.fov.angleUp)
                {
                    return wrong("xrEndFrame: not a pose or a field of view", XR_ERROR_POSE_INVALID);
                }
                g_runtime.shown.at(eye) = number(view.subImage.swapchain);
                g_runtime.shown_size.at(eye) = view.subImage.imageRect.extent;
            }
        }
        return XR_SUCCESS;
    }

    XRAPI_ATTR XrResult XRAPI_CALL xrApplyHapticFeedback(XrSession, const XrHapticActionInfo* info,
                                                         const XrHapticBaseHeader* haptic)
    {
        MAY_FAIL()
        EXPECT_TYPE(info, XR_TYPE_HAPTIC_ACTION_INFO)
        const auto* pulse = reinterpret_cast<const XrHapticVibration*>(haptic);
        EXPECT_TYPE(pulse, XR_TYPE_HAPTIC_VIBRATION)
        g_headset.vibration[path_text(info->subactionPath) == "/user/hand/left" ? 0 : 1] = pulse->amplitude;
        return XR_SUCCESS;
    }

} // extern "C"
