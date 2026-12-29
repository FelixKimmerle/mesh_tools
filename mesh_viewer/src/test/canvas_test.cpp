#include "canvas_test.hpp"

#include "check.hpp"
#include "ui/canvas.hpp"
#include "ui/imgui_layer.hpp"
#include "vulkan/context.hpp"
#include "vulkan/image_frame.hpp"

#include <imgui.h>
#include <implot.h>

#include <iostream>
#include <stdexcept>
#include <string>

using namespace mesh_tools::viewer;

void test_canvas(const VulkanContext& ctx)
{
    std::cout << "canvas: widgets in an image, beside those of the window\n";
    ImageFrame image(ctx);
    ImGuiLayer window(ctx, image.render_pass());
    ImGuiContext* const own = ImGui::GetCurrentContext();
    ImPlotContext* const own_plot = ImPlot::GetCurrentContext();
    const auto back = [&](const std::string& when) {
        check(ImGui::GetCurrentContext() == own && ImPlot::GetCurrentContext() == own_plot,
              "the window's own context is back " + when);
    };
    window.begin_offscreen_frame(100.0f, 100.0f); // the canvas is drawn in the middle of it
    {
        Canvas canvas(ctx, 64, 64, 1.0f);
        back("after its creation");
        int drawn = 0;
        const auto widgets = [&] {
            check(ImGui::GetCurrentContext() != own, "widgets go to the canvas");
            ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
            ImGui::Begin("canvas");
            ImGui::TextUnformatted("text");
            ImGui::End();
            ++drawn;
        };
        const auto record = [&] { ctx.immediate_submit([&](VkCommandBuffer cb) { canvas.record(cb); }); };
        canvas.draw(0.01, widgets);
        back("after drawing");
        record();
        back("after recording");
        for (int i = 0; i < 3; ++i)
        {
            bool thrown = false;
            try
            {
                canvas.draw(0.01, [] {
                    ImGui::Begin("canvas");
                    ImGui::PushID("half");
                    ImGui::PushStyleColor(ImGuiCol_Text, IM_COL32_WHITE);
                    ImGui::BeginChild("way");
                    ImGui::BeginGroup();
                    throw std::runtime_error("through");
                });
            }
            catch (const std::runtime_error& e)
            {
                thrown = std::string(e.what()) == "through";
            }
            check(thrown, "an error in the middle of it is passed on");
            back("after an error");
            record(); // nothing: the last picture stays
            canvas.draw(0.01, widgets);
            back("after drawing again");
            record();
        }
        check(drawn == 4, "it can be drawn after an error");
        try
        {
            canvas.draw(0.01, [] { throw std::runtime_error("the last thing"); });
        }
        catch (const std::runtime_error&)
        {
        }
    }
    back("when the canvas is gone");
    ImGui::Begin("window"); // (crashed here when it was not)
    ImGui::TextUnformatted("still there");
    ImGui::End();
    check(window.end_frame() != nullptr, "the window goes on");
}
