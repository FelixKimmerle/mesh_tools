#include "log_panel.hpp"

#include "panel_names.hpp"
#include "widgets.hpp"

#include <format>
#include <string>

namespace mesh_tools::viewer
{

namespace
{

ImVec4 level_color(logging::Level level)
{
    switch (level)
    {
    case logging::Level::Debug:
        return ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled);
    case logging::Level::Info:
        return ImVec4(0.0f, 1.0f, 0.0f, 1.0f);
    case logging::Level::Warning:
        return ImVec4(1.0f, 1.0f, 0.0f, 1.0f);
    case logging::Level::Error:
        return ImVec4(1.0f, 0.3f, 0.3f, 1.0f);
    }
    return ImGui::GetStyleColorVec4(ImGuiCol_Text);
}

} // namespace

void LogPanel::draw(logging::RingBufferSink& sink, bool* open)
{
    if (open && !*open)
    {
        return;
    }
    if (!ImGui::Begin(panel_names::log, open))
    {
        ImGui::End();
        return;
    }

    // Refresh the local copy only when new records arrived.
    if (sink.revision() != m_revision)
    {
        m_revision = sink.revision();
        m_records = sink.snapshot();
    }

    // --- Toolbar ---
    if (open)
    {
        if (ImGui::SmallButton("Minimize"))
        {
            *open = false;
        }
        widgets::item_tooltip("Hide the Log panel to reclaim viewport space (Ctrl+~)");
        ImGui::SameLine();
    }
    if (ImGui::SmallButton("Clear"))
    {
        sink.clear();
    }
    ImGui::SameLine();
    if (ImGui::SmallButton("Copy"))
    {
        std::string text;
        for (const auto& r : m_records)
        {
            text += std::format("[{}] {:<7} {} {} ({}:{}:{}  {})\n", logging::format_timestamp(r.time),
                                logging::level_name(r.level), r.channel, r.message,
                                logging::relative_file_name(r.location), r.location.line(), r.location.column(),
                                r.location.function_name());
        }
        ImGui::SetClipboardText(text.c_str());
    }
    static constexpr const char* names[] = {"Debug", "Info", "Warning", "Error"};
    for (int i = 0; i < 4; ++i)
    {
        ImGui::SameLine();
        widgets::checkbox(names[i], &m_show[i]);
    }
    ImGui::SameLine();
    widgets::checkbox("Auto-scroll", &m_auto_scroll);
    ImGui::SameLine();
    m_filter.Draw("##filter", -FLT_MIN);
    widgets::item_tooltip("Filter, e.g. \"mesh_io\" or \"-vulkan\" (excludes)");

    // --- Records (one line each; hover for the full message and its source) ---
    const ImGuiTableFlags flags = ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit |
                                  ImGuiTableFlags_Resizable | ImGuiTableFlags_NoSavedSettings;
    if (ImGui::BeginTable("##log", 4, flags))
    {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("Time");
        ImGui::TableSetupColumn("Level");
        ImGui::TableSetupColumn("Source");
        ImGui::TableSetupColumn("Message", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableHeadersRow();

        // Indices of the records passing the filters.
        std::vector<int> visible;
        visible.reserve(m_records.size());
        for (int i = 0; i < int(m_records.size()); ++i)
        {
            const auto& r = m_records[size_t(i)];
            if (!m_show[int(r.level)])
            {
                continue;
            }
            if (m_filter.IsActive())
            {
                const std::string haystack = std::string(r.channel) + " " + r.message;
                if (!m_filter.PassFilter(haystack.c_str()))
                {
                    continue;
                }
            }
            visible.push_back(i);
        }

        ImGuiListClipper clipper;
        clipper.Begin(int(visible.size()));
        while (clipper.Step())
        {
            for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row)
            {
                const auto& r = m_records[size_t(visible[size_t(row)])];
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                const std::string stamp = logging::format_timestamp(r.time);
                ImGui::TextDisabled("%s", stamp.c_str() + 11); // time of day
                ImGui::TableSetColumnIndex(1);
                ImGui::TextColored(level_color(r.level), "%s", logging::level_name(r.level).data());
                ImGui::TableSetColumnIndex(2);
                ImGui::TextDisabled("%.*s", int(r.channel.size()), r.channel.data());
                ImGui::TableSetColumnIndex(3);
                if (r.level >= logging::Level::Warning)
                {
                    ImGui::TextColored(level_color(r.level), "%s", r.message.c_str());
                }
                else
                {
                    ImGui::TextUnformatted(r.message.c_str());
                }
                widgets::item_tooltip(std::format("{}\n\n[{}] {} ({})\n{}:{}:{}\n{}", r.message,
                                                  logging::format_timestamp(r.time), logging::level_name(r.level),
                                                  r.channel, logging::relative_file_name(r.location), r.location.line(),
                                                  r.location.column(), r.location.function_name()));
            }
        }

        if (m_auto_scroll && ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 1.0f)
        {
            ImGui::SetScrollHereY(1.0f);
        }
        ImGui::EndTable();
    }
    ImGui::End();
}

} // namespace mesh_tools::viewer
