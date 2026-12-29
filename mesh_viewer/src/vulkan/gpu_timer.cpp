#include "gpu_timer.hpp"

#include "context.hpp"
#include "vk_check.hpp"

#include <algorithm>

namespace mesh_tools::viewer
{

GpuTimer::GpuTimer(const VulkanContext& ctx) : m_ctx(ctx)
{
    uint32_t count = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(ctx.physical_device(), &count, nullptr);
    std::vector<VkQueueFamilyProperties> families(count);
    vkGetPhysicalDeviceQueueFamilyProperties(ctx.physical_device(), &count, families.data());
    const uint32_t valid_bits = ctx.queue_family() < count ? families[ctx.queue_family()].timestampValidBits : 0;
    const float period = ctx.properties().limits.timestampPeriod;
    m_supported = valid_bits > 0 && period > 0.0f;
    if (!m_supported)
    {
        return;
    }
    m_ns_per_tick = period;
    m_valid_mask = valid_bits >= 64 ? ~uint64_t(0) : (uint64_t(1) << valid_bits) - 1;

    VkQueryPoolCreateInfo info{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    info.queryType = VK_QUERY_TYPE_TIMESTAMP;
    info.queryCount = max_marks + 1;
    for (Slot& slot : m_slots)
    {
        VK_CHECK(vkCreateQueryPool(ctx.device(), &info, ctx.allocator(), &slot.pool));
    }
}

GpuTimer::~GpuTimer()
{
    for (Slot& slot : m_slots)
    {
        if (slot.pool)
        {
            vkDestroyQueryPool(m_ctx.device(), slot.pool, m_ctx.allocator());
        }
    }
}

void GpuTimer::collect(Slot& slot)
{
    if (!slot.pending)
    {
        return;
    }
    const uint32_t n = static_cast<uint32_t>(slot.names.size()) + 1;
    std::array<uint64_t, max_marks + 1> ticks{};
    const VkResult r = vkGetQueryPoolResults(m_ctx.device(), slot.pool, 0, n, n * sizeof(uint64_t), ticks.data(),
                                             sizeof(uint64_t), VK_QUERY_RESULT_64_BIT);
    if (r == VK_NOT_READY)
    {
        return;
    }
    slot.pending = false;
    if (r != VK_SUCCESS)
    {
        return;
    }

    // Same sections as before: smooth, else start over.
    const bool same = m_sections.size() == slot.names.size() &&
                      std::equal(slot.names.begin(), slot.names.end(), m_sections.begin(),
                                 [](const char* name, const Section& s) { return name == s.name; });
    if (!same)
    {
        m_sections.assign(slot.names.size(), {});
        for (size_t i = 0; i < slot.names.size(); ++i)
        {
            m_sections[i].name = slot.names[i];
        }
    }
    for (size_t i = 0; i < slot.names.size(); ++i)
    {
        uint64_t delta = ((ticks[i + 1] & m_valid_mask) - (ticks[i] & m_valid_mask)) & m_valid_mask;
        if (delta > m_valid_mask / 2)
        {
            delta = 0; // a bit earlier than the last one, which happens after sections without work: not years later
        }
        const double ms = double(delta) * m_ns_per_tick * 1e-6;
        Section& s = m_sections[i];
        s.last_ms = ms;
        s.ms = same ? 0.9 * s.ms + 0.1 * ms : ms;
    }
    ++m_frames;
}

void GpuTimer::begin(VkCommandBuffer cb)
{
    m_recording = false;
    if (!m_supported)
    {
        return;
    }
    // Oldest first, so the moving average sees the frames in order.
    for (uint32_t k = 1; k <= m_slots.size(); ++k)
    {
        collect(m_slots[(m_current + k) % m_slots.size()]);
    }

    m_current = (m_current + 1) % m_slots.size();
    Slot& slot = m_slots[m_current];
    if (slot.pending)
    {
        return; // GPU still behind by more than the ring: skip measuring this frame
    }
    slot.names.clear();
    vkCmdResetQueryPool(cb, slot.pool, 0, max_marks + 1);
    vkCmdWriteTimestamp(cb, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, slot.pool, 0);
    m_recording = true;
}

void GpuTimer::mark(VkCommandBuffer cb, const char* name)
{
    Slot& slot = m_slots[m_current];
    if (!m_recording || slot.names.size() >= max_marks)
    {
        return;
    }
    slot.names.push_back(name);
    vkCmdWriteTimestamp(cb, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, slot.pool, static_cast<uint32_t>(slot.names.size()));
    slot.pending = true;
}

double GpuTimer::total_ms() const
{
    double sum = 0.0;
    for (const Section& s : m_sections)
    {
        sum += s.ms;
    }
    return sum;
}

double GpuTimer::last_total_ms() const
{
    double sum = 0.0;
    for (const Section& s : m_sections)
    {
        sum += s.last_ms;
    }
    return sum;
}

} // namespace mesh_tools::viewer
