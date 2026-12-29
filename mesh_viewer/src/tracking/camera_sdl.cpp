// Cameras everywhere but on Linux (Windows: Media Foundation), through SDL.
#ifndef __linux__

#include "camera_source.hpp"

#include <SDL3/SDL.h>

#include <chrono>
#include <cstring>
#include <format>
#include <stdexcept>
#include <thread>

namespace mesh_tools::viewer::tracking
{

namespace
{

class SdlCamera final : public CameraSource
{
  public:
    SdlCamera(SDL_CameraID id, const CameraConfig& config)
    {
        // SDL picks the closest format the camera has and converts to this one.
        SDL_CameraSpec spec{};
        spec.format = SDL_PIXELFORMAT_RGB24;
        spec.colorspace = SDL_COLORSPACE_SRGB;
        spec.width = config.width;
        spec.height = config.height;
        spec.framerate_numerator = config.fps;
        spec.framerate_denominator = 1;
        const char* name = SDL_GetCameraName(id);
        m_name = name ? name : "camera";
        m_camera = SDL_OpenCamera(id, &spec);
        if (!m_camera)
        {
            throw std::runtime_error(std::format("{}: {}", m_name, SDL_GetError()));
        }
        m_name = std::format("{}, {}x{}", m_name, config.width, config.height);
    }
    ~SdlCamera() override
    {
        SDL_CloseCamera(m_camera);
    }
    bool read(Image& out, double& time) override
    {
        const int permission = SDL_GetCameraPermissionState(m_camera);
        if (permission < 0)
        {
            throw std::runtime_error("the system does not allow this program to use the camera");
        }
        SDL_Surface* newest = nullptr;
        for (int tries = 0; tries < 100 && !newest; ++tries)
        {
            while (SDL_Surface* next = permission > 0 ? SDL_AcquireCameraFrame(m_camera, nullptr) : nullptr)
            {
                if (newest)
                {
                    SDL_ReleaseCameraFrame(m_camera, newest);
                }
                newest = next;
            }
            if (!newest)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }
        if (!newest)
        {
            return false;
        }
        time = steady_seconds();
        const bool ok = newest->format == SDL_PIXELFORMAT_RGB24;
        if (ok)
        {
            out.resize(newest->w, newest->h);
            for (int y = 0; y < newest->h; ++y)
            {
                std::memcpy(out.pixel(0, y), static_cast<const uint8_t*>(newest->pixels) + y * newest->pitch,
                            static_cast<size_t>(newest->w) * 3);
            }
        }
        SDL_ReleaseCameraFrame(m_camera, newest);
        return ok;
    }
    std::string description() const override
    {
        return m_name;
    }

  private:
    SDL_Camera* m_camera = nullptr;
    std::string m_name;
};

} // namespace

void init_cameras()
{
    SDL_InitSubSystem(SDL_INIT_CAMERA); // (counted by SDL; failing shows up as "no camera")
}

std::vector<CameraInfo> list_cameras()
{
    std::vector<CameraInfo> out;
    int count = 0;
    if (SDL_CameraID* ids = SDL_GetCameras(&count))
    {
        for (int i = 0; i < count; ++i)
        {
            const char* name = SDL_GetCameraName(ids[i]);
            out.push_back(
                {name ? name : std::format("camera {}", i + 1), name ? name : std::format("camera {}", i + 1)});
        }
        SDL_free(ids);
    }
    return out;
}

std::unique_ptr<CameraSource> open_platform_camera(const CameraConfig& config)
{
    int count = 0;
    SDL_CameraID* ids = SDL_GetCameras(&count);
    SDL_CameraID chosen = 0;
    for (int i = 0; ids && i < count; ++i)
    {
        const char* name = SDL_GetCameraName(ids[i]);
        if (config.source.empty() || (name && config.source == name))
        {
            chosen = ids[i];
            break;
        }
    }
    SDL_free(ids);
    if (chosen == 0)
    {
        throw std::runtime_error(config.source.empty() ? "no camera found"
                                                       : std::format("camera '{}' not found", config.source));
    }
    return std::make_unique<SdlCamera>(chosen, config);
}

} // namespace mesh_tools::viewer::tracking

#endif
