#include "renderer.h"

#include <d3dcompiler.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>

#include "error.h"
#include "shaders.h"

namespace {

constexpr DXGI_FORMAT kColorFormat = DXGI_FORMAT_R8G8B8A8_UNORM;
constexpr DXGI_FORMAT kDepthFormat = DXGI_FORMAT_D32_FLOAT;
constexpr int kFirstGlyph = 32, kGlyphs = 96, kGlyphColumns = 16;  // the first 96 of ASCII
constexpr int kFontHeight = 20;

struct FrameConstants {
    Matrix view_projection;
    float eye[4], right[4], up[4], forward[4];
};
struct ObjectConstants {
    Matrix model;
    Material material;
};
constexpr UINT kFrameWords = sizeof(FrameConstants) / 4, kObjectWords = sizeof(ObjectConstants) / 4;

using Blob = Microsoft::WRL::ComPtr<ID3DBlob>;

Blob compile(const char *entry, const char *model) {
    Blob code, errors;
    const HRESULT result =
        D3DCompile(kShaders, sizeof kShaders - 1, "shaders.h", nullptr, nullptr, entry, model,
                   D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, code.GetAddressOf(), errors.GetAddressOf());
    if (FAILED(result) && errors) {
        throw std::runtime_error(static_cast<const char *>(errors->GetBufferPointer()));
    }
    check(result, "D3DCompile");
    return code;
}

D3D12_SHADER_BYTECODE bytes(const Blob &blob) {
    return {blob->GetBufferPointer(), blob->GetBufferSize()};
}

D3D12_RESOURCE_DESC texture(DXGI_FORMAT format, UINT width, UINT height, UINT samples,
                            D3D12_RESOURCE_FLAGS flags) {
    D3D12_RESOURCE_DESC d{};
    d.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
    d.Width = width;
    d.Height = height;
    d.DepthOrArraySize = 1;
    d.MipLevels = 1;
    d.Format = format;
    d.SampleDesc.Count = samples;
    d.Flags = flags;
    return d;
}

D3D12_HEAP_PROPERTIES heap(D3D12_HEAP_TYPE type) {
    D3D12_HEAP_PROPERTIES p{};
    p.Type = type;
    return p;
}

// Rows of a texture in a buffer must start at multiples of 256 bytes.
UINT row_pitch(UINT bytes_per_row) { return (bytes_per_row + 255) & ~255u; }

void copy(float (&out)[4], Float3 v, float w) {
    out[0] = v.x, out[1] = v.y, out[2] = v.z, out[3] = w;
}

}  // namespace

Renderer::Renderer(HWND window, UINT width, UINT height, bool software)
    : width_(width), height_(height) {
    create_device(window, software);
    create_pipelines();
    create_hud();
    create_targets();
}

Renderer::~Renderer() {
    if (queue_ && fence_ && event_) {
        // The graphics card may still use our memory; a failure here cannot be handled anyway.
        const UINT64 value = ++fence_value_;
        if (SUCCEEDED(queue_->Signal(fence_.Get(), value)) &&
            SUCCEEDED(fence_->SetEventOnCompletion(value, event_))) {
            WaitForSingleObject(event_, 2000);
        }
    }
    if (event_) CloseHandle(event_);
}

void Renderer::create_device(HWND window, bool software) {
#ifndef NDEBUG
    Com<ID3D12Debug> debug;
    if (SUCCEEDED(D3D12GetDebugInterface(IID_PPV_ARGS(debug.GetAddressOf())))) debug->EnableDebugLayer();
#endif
    Com<IDXGIFactory4> factory;
    check(CreateDXGIFactory1(IID_PPV_ARGS(factory.GetAddressOf())), "CreateDXGIFactory1");
    Com<IDXGIAdapter> adapter;
    // Without a software renderer (Wine has none) the default adapter does the work.
    if (software) factory->EnumWarpAdapter(IID_PPV_ARGS(adapter.GetAddressOf()));
    check(D3D12CreateDevice(adapter.Get(), D3D_FEATURE_LEVEL_11_0, IID_PPV_ARGS(device_.GetAddressOf())),
          "D3D12CreateDevice");

    const D3D12_COMMAND_QUEUE_DESC queue{};
    check(device_->CreateCommandQueue(&queue, IID_PPV_ARGS(queue_.GetAddressOf())), "CreateCommandQueue");

    DXGI_SWAP_CHAIN_DESC1 chain{};
    chain.Width = width_;
    chain.Height = height_;
    chain.Format = kColorFormat;
    chain.SampleDesc.Count = 1;
    chain.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    chain.BufferCount = kFrames;
    chain.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    Com<IDXGISwapChain1> first;
    check(factory->CreateSwapChainForHwnd(queue_.Get(), window, &chain, nullptr, nullptr,
                                          first.GetAddressOf()),
          "CreateSwapChainForHwnd");
    check(first.As(&swapchain_), "IDXGISwapChain3");
    factory->MakeWindowAssociation(window, DXGI_MWA_NO_ALT_ENTER);

    D3D12_DESCRIPTOR_HEAP_DESC targets{};
    targets.Type = D3D12_DESCRIPTOR_HEAP_TYPE_RTV;
    targets.NumDescriptors = kFrames + 1;  // the last one is the multisampled target
    check(device_->CreateDescriptorHeap(&targets, IID_PPV_ARGS(target_heap_.GetAddressOf())), "target heap");
    target_size_ = device_->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV);
    D3D12_DESCRIPTOR_HEAP_DESC depths{};
    depths.Type = D3D12_DESCRIPTOR_HEAP_TYPE_DSV;
    depths.NumDescriptors = 1;
    check(device_->CreateDescriptorHeap(&depths, IID_PPV_ARGS(depth_heap_.GetAddressOf())), "depth heap");

    for (auto &allocator : allocators_) {
        check(device_->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT,
                                              IID_PPV_ARGS(allocator.GetAddressOf())),
              "CreateCommandAllocator");
    }
    check(device_->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, allocators_[0].Get(), nullptr,
                                     IID_PPV_ARGS(list_.GetAddressOf())),
          "CreateCommandList");
    check(list_->Close(), "Close");
    check(device_->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(fence_.GetAddressOf())), "CreateFence");
    event_ = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    if (!event_) throw std::runtime_error("CreateEvent failed");
}

void Renderer::create_pipelines() {
    D3D12_DESCRIPTOR_RANGE range{};
    range.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
    range.NumDescriptors = 1;
    D3D12_ROOT_PARAMETER parameters[3]{};
    parameters[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS;
    parameters[0].Constants = {0, 0, kFrameWords};
    // b1 needs 17 words; the 64-word limit leaves room for 32 frame words and the font table.
    parameters[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS;
    parameters[1].Constants = {1, 0, kObjectWords};
    parameters[2].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
    parameters[2].DescriptorTable = {1, &range};
    D3D12_STATIC_SAMPLER_DESC sampler{};
    sampler.Filter = D3D12_FILTER_MIN_MAG_MIP_POINT;
    sampler.AddressU = sampler.AddressV = sampler.AddressW = D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
    sampler.MaxLOD = D3D12_FLOAT32_MAX;
    D3D12_ROOT_SIGNATURE_DESC root{};
    root.NumParameters = 3;
    root.pParameters = parameters;
    root.NumStaticSamplers = 1;
    root.pStaticSamplers = &sampler;
    root.Flags = D3D12_ROOT_SIGNATURE_FLAG_ALLOW_INPUT_ASSEMBLER_INPUT_LAYOUT;
    Blob blob, errors;
    check(D3D12SerializeRootSignature(&root, D3D_ROOT_SIGNATURE_VERSION_1, blob.GetAddressOf(),
                                      errors.GetAddressOf()),
          "D3D12SerializeRootSignature");
    check(device_->CreateRootSignature(0, blob->GetBufferPointer(), blob->GetBufferSize(),
                                       IID_PPV_ARGS(root_.GetAddressOf())),
          "CreateRootSignature");

    const auto element = [](const char *name, DXGI_FORMAT format, UINT offset) {
        return D3D12_INPUT_ELEMENT_DESC{
            name, 0, format, 0, offset, D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0};
    };
    const D3D12_INPUT_ELEMENT_DESC mesh_layout[] = {
        element("POSITION", DXGI_FORMAT_R32G32B32_FLOAT, 0),
        element("NORMAL", DXGI_FORMAT_R32G32B32_FLOAT, 12),
        element("COLOR", DXGI_FORMAT_R8G8B8A8_UNORM, 24)};
    const D3D12_INPUT_ELEMENT_DESC hud_layout[] = {
        element("POSITION", DXGI_FORMAT_R32G32_FLOAT, 0),
        element("TEXCOORD", DXGI_FORMAT_R32G32_FLOAT, 8),
        element("COLOR", DXGI_FORMAT_R8G8B8A8_UNORM, 16)};

    D3D12_GRAPHICS_PIPELINE_STATE_DESC p{};
    p.pRootSignature = root_.Get();
    p.SampleMask = 0xFFFFFFFF;
    p.RasterizerState.FillMode = D3D12_FILL_MODE_SOLID;
    p.RasterizerState.CullMode = D3D12_CULL_MODE_NONE;  // thin parts are visible from both sides
    p.RasterizerState.DepthClipEnable = TRUE;
    p.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
    p.NumRenderTargets = 1;
    p.RTVFormats[0] = kColorFormat;
    p.DSVFormat = kDepthFormat;
    p.SampleDesc.Count = kSamples;
    auto &blend = p.BlendState.RenderTarget[0];
    blend.SrcBlend = D3D12_BLEND_SRC_ALPHA;
    blend.DestBlend = D3D12_BLEND_INV_SRC_ALPHA;
    blend.BlendOp = blend.BlendOpAlpha = D3D12_BLEND_OP_ADD;
    blend.SrcBlendAlpha = D3D12_BLEND_ZERO;
    blend.DestBlendAlpha = D3D12_BLEND_ONE;
    blend.LogicOp = D3D12_LOGIC_OP_NOOP;
    blend.RenderTargetWriteMask = D3D12_COLOR_WRITE_ENABLE_ALL;

    const auto create = [&](const char *vertex, const char *pixel, D3D12_INPUT_LAYOUT_DESC layout,
                            Com<ID3D12PipelineState> &out) {
        const Blob vs = compile(vertex, "vs_5_0"), ps = compile(pixel, "ps_5_0");
        p.VS = bytes(vs);
        p.PS = bytes(ps);
        p.InputLayout = layout;
        check(device_->CreateGraphicsPipelineState(&p, IID_PPV_ARGS(out.GetAddressOf())), vertex);
    };
    p.DepthStencilState.DepthEnable = TRUE;
    p.DepthStencilState.DepthWriteMask = D3D12_DEPTH_WRITE_MASK_ALL;
    p.DepthStencilState.DepthFunc = D3D12_COMPARISON_FUNC_GREATER;
    create("mesh_vertex", "mesh_pixel", {mesh_layout, 3}, mesh_pipeline_);
    p.DepthStencilState.DepthWriteMask = D3D12_DEPTH_WRITE_MASK_ZERO;
    p.DepthStencilState.DepthFunc = D3D12_COMPARISON_FUNC_GREATER_EQUAL;
    create("sky_vertex", "sky_pixel", {nullptr, 0}, sky_pipeline_);
    p.DepthStencilState.DepthEnable = FALSE;
    blend.BlendEnable = TRUE;
    create("hud_vertex", "hud_pixel", {hud_layout, 3}, hud_pipeline_);
}

Renderer::Com<ID3D12Resource> Renderer::buffer(D3D12_HEAP_TYPE type, UINT64 size,
                                               D3D12_RESOURCE_STATES state) {
    D3D12_RESOURCE_DESC d{};
    d.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
    d.Width = size;
    d.Height = d.DepthOrArraySize = d.MipLevels = 1;
    d.SampleDesc.Count = 1;
    d.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
    const D3D12_HEAP_PROPERTIES properties = heap(type);
    Com<ID3D12Resource> resource;
    check(device_->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &d, state, nullptr,
                                           IID_PPV_ARGS(resource.GetAddressOf())),
          "buffer");
    return resource;
}

void Renderer::create_hud() {
    const D3D12_RANGE none{0, 0};
    for (UINT i = 0; i < kFrames; ++i) {
        hud_buffer_[i] = buffer(D3D12_HEAP_TYPE_UPLOAD, kMaxHudVertices * sizeof(HudVertex),
                                D3D12_RESOURCE_STATE_GENERIC_READ);
        check(hud_buffer_[i]->Map(0, &none, reinterpret_cast<void **>(&hud_memory_[i])), "Map");
    }
}

void Renderer::create_targets() {
    for (UINT i = 0; i < kFrames; ++i) {
        check(swapchain_->GetBuffer(i, IID_PPV_ARGS(back_[i].GetAddressOf())), "GetBuffer");
        device_->CreateRenderTargetView(back_[i].Get(), nullptr, target(i));
    }
    const D3D12_HEAP_PROPERTIES properties = heap(D3D12_HEAP_TYPE_DEFAULT);
    const D3D12_RESOURCE_DESC color =
        texture(kColorFormat, width_, height_, kSamples, D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET);
    D3D12_CLEAR_VALUE clear{};
    clear.Format = kColorFormat;
    check(device_->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &color,
                                           D3D12_RESOURCE_STATE_RENDER_TARGET, &clear,
                                           IID_PPV_ARGS(color_.ReleaseAndGetAddressOf())),
          "colour target");
    device_->CreateRenderTargetView(color_.Get(), nullptr, target(kFrames));

    const D3D12_RESOURCE_DESC depth =
        texture(kDepthFormat, width_, height_, kSamples, D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL);
    clear = {};
    clear.Format = kDepthFormat;
    check(device_->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &depth,
                                           D3D12_RESOURCE_STATE_DEPTH_WRITE, &clear,
                                           IID_PPV_ARGS(depth_.ReleaseAndGetAddressOf())),
          "depth target");
    device_->CreateDepthStencilView(depth_.Get(), nullptr, depth_heap_->GetCPUDescriptorHandleForHeapStart());
}

D3D12_CPU_DESCRIPTOR_HANDLE Renderer::target(UINT index) const {
    D3D12_CPU_DESCRIPTOR_HANDLE handle = target_heap_->GetCPUDescriptorHandleForHeapStart();
    handle.ptr += static_cast<SIZE_T>(index) * target_size_;
    return handle;
}

void Renderer::transition(ID3D12Resource *resource, D3D12_RESOURCE_STATES before,
                          D3D12_RESOURCE_STATES after) {
    D3D12_RESOURCE_BARRIER barrier{};
    barrier.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
    barrier.Transition = {resource, D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES, before, after};
    list_->ResourceBarrier(1, &barrier);
}

void Renderer::wait_idle() {
    const UINT64 value = ++fence_value_;
    check(queue_->Signal(fence_.Get(), value), "Signal");
    if (fence_->GetCompletedValue() < value) {
        check(fence_->SetEventOnCompletion(value, event_), "SetEventOnCompletion");
        WaitForSingleObject(event_, INFINITE);
    }
}

void Renderer::execute_and_wait() {
    check(list_->Close(), "Close");
    ID3D12CommandList *lists[] = {list_.Get()};
    queue_->ExecuteCommandLists(1, lists);
    wait_idle();
}

Renderer::MeshRange Renderer::add(const Mesh &mesh) {
    const MeshRange range{static_cast<UINT>(pending_.size()), static_cast<UINT>(mesh.size())};
    pending_.insert(pending_.end(), mesh.begin(), mesh.end());
    return range;
}

void Renderer::upload() {
    wait_idle();
    check(allocators_[0]->Reset(), "Reset");
    check(list_->Reset(allocators_[0].Get(), nullptr), "Reset");

    const UINT64 size = pending_.size() * sizeof(Vertex);
    const Com<ID3D12Resource> staging =
        buffer(D3D12_HEAP_TYPE_UPLOAD, size, D3D12_RESOURCE_STATE_GENERIC_READ);
    const D3D12_RANGE none{0, 0};
    void *memory = nullptr;
    check(staging->Map(0, &none, &memory), "Map");
    std::memcpy(memory, pending_.data(), size);
    staging->Unmap(0, nullptr);
    vertices_ = buffer(D3D12_HEAP_TYPE_DEFAULT, size, D3D12_RESOURCE_STATE_COMMON);
    list_->CopyBufferRegion(vertices_.Get(), 0, staging.Get(), 0, size);
    transition(vertices_.Get(), D3D12_RESOURCE_STATE_COPY_DEST,
               D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER);
    execute_and_wait();
    pending_.clear();
    create_font();
}

// Windows draws the letters once into a bitmap, which becomes a texture.
void Renderer::create_font() {
    const HDC dc = CreateCompatibleDC(nullptr);
    const HFONT font = CreateFontW(-kFontHeight, 0, 0, 0, FW_SEMIBOLD, FALSE, FALSE, FALSE,
                                   DEFAULT_CHARSET, OUT_TT_PRECIS, CLIP_DEFAULT_PRECIS,
                                   ANTIALIASED_QUALITY, FIXED_PITCH | FF_MODERN, L"Consolas");
    const HGDIOBJ old_font = SelectObject(dc, font);
    TEXTMETRICW metrics{};
    GetTextMetricsW(dc, &metrics);
    const int cell_width = metrics.tmAveCharWidth + 1, cell_height = metrics.tmHeight;
    const int width = cell_width * kGlyphColumns;
    const int height = cell_height * (kGlyphs / kGlyphColumns);

    BITMAPINFO info{};
    info.bmiHeader.biSize = sizeof info.bmiHeader;
    info.bmiHeader.biWidth = width;
    info.bmiHeader.biHeight = -height;
    info.bmiHeader.biPlanes = 1;
    info.bmiHeader.biBitCount = 32;
    void *pixels = nullptr;
    const HBITMAP bitmap = CreateDIBSection(dc, &info, DIB_RGB_COLORS, &pixels, nullptr, 0);
    if (!bitmap) throw std::runtime_error("CreateDIBSection failed");
    const HGDIOBJ old_bitmap = SelectObject(dc, bitmap);
    SetBkColor(dc, RGB(0, 0, 0));
    SetTextColor(dc, RGB(255, 255, 255));
    for (int i = 0; i < kGlyphs; ++i) {
        const wchar_t letter = static_cast<wchar_t>(kFirstGlyph + i);
        TextOutW(dc, i % kGlyphColumns * cell_width, i / kGlyphColumns * cell_height, &letter, 1);
    }
    // The last cell (an unprintable character) is solid, for drawing rectangles.
    RECT solid{(kGlyphColumns - 1) * cell_width, height - cell_height, width, height};
    FillRect(dc, &solid, static_cast<HBRUSH>(GetStockObject(WHITE_BRUSH)));
    GdiFlush();

    const UINT pitch = row_pitch(static_cast<UINT>(width));
    const Com<ID3D12Resource> staging =
        buffer(D3D12_HEAP_TYPE_UPLOAD, static_cast<UINT64>(pitch) * static_cast<UINT>(height),
               D3D12_RESOURCE_STATE_GENERIC_READ);
    const D3D12_RANGE none{0, 0};
    std::uint8_t *out = nullptr;
    check(staging->Map(0, &none, reinterpret_cast<void **>(&out)), "Map");
    const auto *in = static_cast<const std::uint32_t *>(pixels);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            out[static_cast<std::size_t>(y) * pitch + static_cast<std::size_t>(x)] =
                static_cast<std::uint8_t>(in[y * width + x] >> 8 & 0xFF);
        }
    }
    staging->Unmap(0, nullptr);
    SelectObject(dc, old_bitmap);
    SelectObject(dc, old_font);
    DeleteObject(bitmap);
    DeleteObject(font);
    DeleteDC(dc);

    const D3D12_HEAP_PROPERTIES properties = heap(D3D12_HEAP_TYPE_DEFAULT);
    const D3D12_RESOURCE_DESC desc = texture(DXGI_FORMAT_R8_UNORM, static_cast<UINT>(width),
                                             static_cast<UINT>(height), 1, D3D12_RESOURCE_FLAG_NONE);
    check(device_->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &desc,
                                           D3D12_RESOURCE_STATE_COPY_DEST, nullptr,
                                           IID_PPV_ARGS(font_.ReleaseAndGetAddressOf())),
          "font texture");
    check(allocators_[0]->Reset(), "Reset");
    check(list_->Reset(allocators_[0].Get(), nullptr), "Reset");
    D3D12_TEXTURE_COPY_LOCATION to{}, from{};
    to.pResource = font_.Get();
    to.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
    from.pResource = staging.Get();
    from.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
    from.PlacedFootprint.Footprint = {DXGI_FORMAT_R8_UNORM, static_cast<UINT>(width),
                                      static_cast<UINT>(height), 1, pitch};
    list_->CopyTextureRegion(&to, 0, 0, 0, &from, nullptr);
    transition(font_.Get(), D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
    execute_and_wait();

    D3D12_DESCRIPTOR_HEAP_DESC heap_desc{};
    heap_desc.Type = D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV;
    heap_desc.NumDescriptors = 1;
    heap_desc.Flags = D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE;
    check(device_->CreateDescriptorHeap(&heap_desc, IID_PPV_ARGS(font_heap_.ReleaseAndGetAddressOf())),
          "font heap");
    device_->CreateShaderResourceView(font_.Get(), nullptr, font_heap_->GetCPUDescriptorHandleForHeapStart());
    cell_width_ = static_cast<float>(cell_width);
    cell_height_ = static_cast<float>(cell_height);
}

void Renderer::resize(UINT width, UINT height) {
    if (width == 0 || height == 0 || (width == width_ && height == height_)) return;
    wait_idle();
    width_ = width;
    height_ = height;
    for (auto &back : back_) back.Reset();
    check(swapchain_->ResizeBuffers(kFrames, width, height, kColorFormat, 0), "ResizeBuffers");
    create_targets();
}

float Renderer::text_width(std::wstring_view line) const {
    return cell_width_ * static_cast<float>(line.size());
}

void Renderer::rectangle(float x, float y, float width, float height, std::uint32_t color) {
    // The middle of the solid cell.
    const float u = 1 - 0.5f / kGlyphColumns, v = 1 - 0.5f * kGlyphColumns / kGlyphs;
    const HudVertex a{x, y, u, v, color}, b{x + width, y, u, v, color};
    const HudVertex c{x, y + height, u, v, color}, d{x + width, y + height, u, v, color};
    hud_.insert(hud_.end(), {a, b, c, b, d, c});
}

void Renderer::text(float x, float y, std::wstring_view line, std::uint32_t color, float scale) {
    const float width = scale * cell_width_, height = scale * cell_height_;
    constexpr float du = 1.0f / kGlyphColumns, dv = static_cast<float>(kGlyphColumns) / kGlyphs;
    x = std::floor(x);
    y = std::floor(y);
    for (const wchar_t letter : line) {
        // Anything outside ASCII, such as a letter in a device name, becomes a question mark.
        const int glyph = letter >= kFirstGlyph && letter < kFirstGlyph + kGlyphs - 1
                              ? letter - kFirstGlyph
                              : L'?' - kFirstGlyph;
        if (glyph != 0) {
            const float u = static_cast<float>(glyph % kGlyphColumns) * du;
            const float v = static_cast<float>(glyph / kGlyphColumns) * dv;
            const HudVertex a{x, y, u, v, color}, b{x + width, y, u + du, v, color};
            const HudVertex c{x, y + height, u, v + dv, color};
            const HudVertex d{x + width, y + height, u + du, v + dv, color};
            hud_.insert(hud_.end(), {a, b, c, b, d, c});
        }
        x += width;
    }
}

void Renderer::render(const Camera &camera, const std::vector<Draw> &draws, float seconds) {
    const UINT frame = swapchain_->GetCurrentBackBufferIndex();
    if (fence_->GetCompletedValue() < frame_fence_[frame]) {
        check(fence_->SetEventOnCompletion(frame_fence_[frame], event_), "SetEventOnCompletion");
        WaitForSingleObject(event_, INFINITE);
    }
    check(allocators_[frame]->Reset(), "Reset");
    check(list_->Reset(allocators_[frame].Get(), nullptr), "Reset");

    const float aspect = static_cast<float>(width_) / static_cast<float>(height_);
    FrameConstants constants;
    constants.view_projection = view_projection(camera, aspect);
    copy(constants.eye, camera.eye, camera.half_height);
    copy(constants.right, camera.right, aspect);
    copy(constants.up, camera.up, seconds);
    copy(constants.forward, camera.forward, 0);

    const D3D12_CPU_DESCRIPTOR_HANDLE color = target(kFrames);
    const D3D12_CPU_DESCRIPTOR_HANDLE depth = depth_heap_->GetCPUDescriptorHandleForHeapStart();
    const D3D12_VIEWPORT viewport{0, 0, static_cast<float>(width_), static_cast<float>(height_), 0, 1};
    const D3D12_RECT scissor{0, 0, static_cast<LONG>(width_), static_cast<LONG>(height_)};
    list_->RSSetViewports(1, &viewport);
    list_->RSSetScissorRects(1, &scissor);
    list_->OMSetRenderTargets(1, &color, FALSE, &depth);
    list_->ClearDepthStencilView(depth, D3D12_CLEAR_FLAG_DEPTH, 0, 0, 0, nullptr);
    list_->SetGraphicsRootSignature(root_.Get());
    ID3D12DescriptorHeap *heaps[] = {font_heap_.Get()};
    list_->SetDescriptorHeaps(1, heaps);
    list_->SetGraphicsRoot32BitConstants(0, kFrameWords, &constants, 0);
    list_->SetGraphicsRootDescriptorTable(2, font_heap_->GetGPUDescriptorHandleForHeapStart());
    list_->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);

    const D3D12_VERTEX_BUFFER_VIEW mesh_view{vertices_->GetGPUVirtualAddress(),
                                             static_cast<UINT>(vertices_->GetDesc().Width),
                                             sizeof(Vertex)};
    list_->IASetVertexBuffers(0, 1, &mesh_view);
    list_->SetPipelineState(mesh_pipeline_.Get());
    for (const Draw &draw : draws) {
        const ObjectConstants object{draw.model, draw.material};
        list_->SetGraphicsRoot32BitConstants(1, kObjectWords, &object, 0);
        list_->DrawInstanced(draw.mesh.count, 1, draw.mesh.first, 0);
    }
    list_->SetPipelineState(sky_pipeline_.Get());
    list_->DrawInstanced(3, 1, 0, 0);

    // Text arrives in pixels from the top left; the graphics card wants -1 to 1.
    const std::size_t count = std::min<std::size_t>(hud_.size(), kMaxHudVertices);
    for (std::size_t i = 0; i < count; ++i) {
        HudVertex v = hud_[i];
        v.x = v.x * 2 / static_cast<float>(width_) - 1;
        v.y = 1 - v.y * 2 / static_cast<float>(height_);
        hud_memory_[frame][i] = v;
    }
    hud_.clear();
    const D3D12_VERTEX_BUFFER_VIEW hud_view{hud_buffer_[frame]->GetGPUVirtualAddress(),
                                            kMaxHudVertices * sizeof(HudVertex), sizeof(HudVertex)};
    list_->IASetVertexBuffers(0, 1, &hud_view);
    list_->SetPipelineState(hud_pipeline_.Get());
    list_->DrawInstanced(static_cast<UINT>(count), 1, 0, 0);

    transition(color_.Get(), D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_RESOLVE_SOURCE);
    transition(back_[frame].Get(), D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_RESOLVE_DEST);
    list_->ResolveSubresource(back_[frame].Get(), 0, color_.Get(), 0, kColorFormat);
    transition(color_.Get(), D3D12_RESOURCE_STATE_RESOLVE_SOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET);
    transition(back_[frame].Get(), D3D12_RESOURCE_STATE_RESOLVE_DEST, D3D12_RESOURCE_STATE_PRESENT);
    check(list_->Close(), "Close");
    ID3D12CommandList *lists[] = {list_.Get()};
    queue_->ExecuteCommandLists(1, lists);
    check(swapchain_->Present(1, 0), "Present");
    frame_fence_[frame] = ++fence_value_;
    check(queue_->Signal(fence_.Get(), fence_value_), "Signal");
}

void Renderer::save(const std::wstring &path) {
    wait_idle();
    // The multisampled target still holds the last picture, whatever Present did with its copy.
    const D3D12_HEAP_PROPERTIES properties = heap(D3D12_HEAP_TYPE_DEFAULT);
    const D3D12_RESOURCE_DESC desc = texture(kColorFormat, width_, height_, 1, D3D12_RESOURCE_FLAG_NONE);
    Com<ID3D12Resource> flat;
    check(device_->CreateCommittedResource(&properties, D3D12_HEAP_FLAG_NONE, &desc,
                                           D3D12_RESOURCE_STATE_RESOLVE_DEST, nullptr,
                                           IID_PPV_ARGS(flat.GetAddressOf())),
          "picture");
    const UINT pitch = row_pitch(width_ * 4);
    const Com<ID3D12Resource> memory = buffer(D3D12_HEAP_TYPE_READBACK, static_cast<UINT64>(pitch) * height_,
                                              D3D12_RESOURCE_STATE_COPY_DEST);
    check(allocators_[0]->Reset(), "Reset");
    check(list_->Reset(allocators_[0].Get(), nullptr), "Reset");
    transition(color_.Get(), D3D12_RESOURCE_STATE_RENDER_TARGET, D3D12_RESOURCE_STATE_RESOLVE_SOURCE);
    list_->ResolveSubresource(flat.Get(), 0, color_.Get(), 0, kColorFormat);
    transition(color_.Get(), D3D12_RESOURCE_STATE_RESOLVE_SOURCE, D3D12_RESOURCE_STATE_RENDER_TARGET);
    transition(flat.Get(), D3D12_RESOURCE_STATE_RESOLVE_DEST, D3D12_RESOURCE_STATE_COPY_SOURCE);
    D3D12_TEXTURE_COPY_LOCATION to{}, from{};
    from.pResource = flat.Get();
    from.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
    to.pResource = memory.Get();
    to.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
    to.PlacedFootprint.Footprint = {kColorFormat, width_, height_, 1, pitch};
    list_->CopyTextureRegion(&to, 0, 0, 0, &from, nullptr);
    execute_and_wait();

    const std::uint8_t *in = nullptr;
    check(memory->Map(0, nullptr, reinterpret_cast<void **>(const_cast<std::uint8_t **>(&in))), "Map");
    std::vector<std::uint8_t> out(static_cast<std::size_t>(width_) * height_ * 4);
    for (UINT y = 0; y < height_; ++y) {
        for (UINT x = 0; x < width_; ++x) {
            const std::uint8_t *p = in + static_cast<std::size_t>(y) * pitch + static_cast<std::size_t>(x) * 4;
            std::uint8_t *q = out.data() + (static_cast<std::size_t>(y) * width_ + x) * 4;
            q[0] = p[2], q[1] = p[1], q[2] = p[0], q[3] = 255;
        }
    }
    memory->Unmap(0, nullptr);

    BITMAPINFOHEADER info{};
    info.biSize = sizeof info;
    info.biWidth = static_cast<LONG>(width_);
    info.biHeight = -static_cast<LONG>(height_);
    info.biPlanes = 1;
    info.biBitCount = 32;
    BITMAPFILEHEADER header{};
    header.bfType = 0x4D42;
    header.bfOffBits = sizeof header + sizeof info;
    header.bfSize = header.bfOffBits + static_cast<DWORD>(out.size());
    const HANDLE file = CreateFileW(path.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, 0, nullptr);
    if (file == INVALID_HANDLE_VALUE) throw std::runtime_error("cannot write the picture");
    DWORD written = 0;
    const bool ok = WriteFile(file, &header, sizeof header, &written, nullptr) &&
                    WriteFile(file, &info, sizeof info, &written, nullptr) &&
                    WriteFile(file, out.data(), static_cast<DWORD>(out.size()), &written, nullptr);
    CloseHandle(file);
    if (!ok) throw std::runtime_error("cannot write the picture");
}
