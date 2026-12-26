// Direct3D 12 renderer: lit meshes on procedural ground, a sky and text on top.
#pragma once

#include <windows.h>

#include <d3d12.h>
#include <dxgi1_4.h>
#include <wrl/client.h>

#include <string>
#include <string_view>
#include <vector>

#include "scene.h"

enum class Material : std::uint32_t { Lit, Ground, Shadow };

class Renderer {
public:
    struct MeshRange {
        UINT first, count;
    };
    struct Draw {
        MeshRange mesh;
        Matrix model;
        Material material;
    };

    Renderer(HWND window, UINT width, UINT height, bool software);
    ~Renderer();
    Renderer(const Renderer &) = delete;
    Renderer &operator=(const Renderer &) = delete;

    // Meshes stay on the graphics card. Add all of them, then call upload() once.
    MeshRange add(const Mesh &mesh);
    void upload();

    void resize(UINT width, UINT height);
    UINT width() const { return width_; }
    UINT height() const { return height_; }

    void text(float x, float y, std::wstring_view line, std::uint32_t color, float scale = 1);
    void rectangle(float x, float y, float width, float height, std::uint32_t color);
    float text_width(std::wstring_view line) const;
    float line_height() const { return cell_height_; }

    void render(const Camera &camera, const std::vector<Draw> &draws, float seconds);
    // Saves the picture that render() drew last as a BMP file.
    void save(const std::wstring &path);

private:
    template <class T>
    using Com = Microsoft::WRL::ComPtr<T>;
    static constexpr UINT kFrames = 2, kSamples = 4, kMaxHudVertices = 24000;

    struct HudVertex {
        float x, y, u, v;
        std::uint32_t color;
    };

    void create_device(HWND window, bool software);
    void create_pipelines();
    void create_font();
    void create_targets();
    void create_hud();
    Com<ID3D12Resource> buffer(D3D12_HEAP_TYPE heap, UINT64 size, D3D12_RESOURCE_STATES state);
    void execute_and_wait();
    void wait_idle();
    void transition(ID3D12Resource *resource, D3D12_RESOURCE_STATES before,
                    D3D12_RESOURCE_STATES after);
    D3D12_CPU_DESCRIPTOR_HANDLE target(UINT index) const;

    UINT width_, height_;
    Com<ID3D12Device> device_;
    Com<ID3D12CommandQueue> queue_;
    Com<IDXGISwapChain3> swapchain_;
    Com<ID3D12DescriptorHeap> target_heap_, depth_heap_, font_heap_;
    Com<ID3D12Resource> back_[kFrames], color_, depth_, font_, vertices_, hud_buffer_[kFrames];
    HudVertex *hud_memory_[kFrames] = {};
    Com<ID3D12CommandAllocator> allocators_[kFrames];
    Com<ID3D12GraphicsCommandList> list_;
    Com<ID3D12RootSignature> root_;
    Com<ID3D12PipelineState> mesh_pipeline_, sky_pipeline_, hud_pipeline_;
    Com<ID3D12Fence> fence_;
    HANDLE event_ = nullptr;
    UINT64 fence_value_ = 0, frame_fence_[kFrames] = {};
    UINT target_size_ = 0;
    Mesh pending_;
    std::vector<HudVertex> hud_;
    float cell_width_ = 0, cell_height_ = 0;
};
