#include <stdlib.h>
#include "app_everest_renderer.h"
#include "svc_assets.h"
#include "../frame.h"

static browser_frame_t frame;
static _Alignas(64) uint16_t pixels[EVEREST_RENDER_WIDTH * EVEREST_RENDER_HEIGHT];

__attribute__((export_name("allocate")))
void *allocate(unsigned n) { return malloc(n); }

// Same planes and byte order as svc_assets_load() on the chip (supports EVST v4 & v3).
__attribute__((export_name("init")))
browser_frame_t *init(const evst_asset_v4_header_t *h, unsigned size)
{
    if (size < sizeof(*h) || h->magic != EVST_ASSET_MAGIC ||
        (h->version != EVST_ASSET_VERSION_V4 && h->version != EVST_ASSET_VERSION_V3) ||
        h->data_size != size - sizeof(*h)) return NULL;
    if (h->peak_w == 0 || h->peak_w > 1024 || h->peak_h == 0 || h->peak_h > 1024 ||
        h->fg_w == 0 || h->fg_w > 720 || h->fg_h == 0 || h->fg_h > 720 ||
        h->cloud_w == 0 || h->cloud_w > 1024 || h->cloud_h == 0 || h->cloud_h > 512) return NULL;
    size_t p = (size_t)h->peak_w * h->peak_h;
    size_t f = (size_t)h->fg_w * h->fg_h;
    size_t c = (size_t)h->cloud_w * h->cloud_h;
    const uint8_t *peak = (const uint8_t *)(h + 1);
    const uint8_t *peak_alpha = NULL;
    const uint8_t *fg = NULL;
    const uint8_t *cloud = NULL;
    if (h->version == EVST_ASSET_VERSION_V4) {
        if (3*p + 3*f + 3*c != h->data_size) return NULL;
        peak_alpha = peak + 2*p;
        fg = peak + 3*p;
    } else {
        if (2*p + 3*f + 3*c != h->data_size) return NULL;
        fg = peak + 2*p;
    }
    cloud = fg + 3*f;
    everest_assets_t assets = {
        .color_rgb565 = (const uint16_t *)peak, .peak_alpha = peak_alpha,
        .color_w = h->peak_w, .color_h = h->peak_h,
        .fg_rgb565 = (const uint16_t *)fg, .fg_alpha = fg + 2*f,
        .fg_w = h->fg_w, .fg_h = h->fg_h, .fg_y_offset = h->fg_y_offset,
        .cloud_rgb565 = (const uint16_t *)cloud, .cloud_alpha = cloud + 2*c,
        .cloud_w = h->cloud_w, .cloud_h = h->cloud_h, .cloud_y_offset = h->cloud_y_offset,
        .peak_x = h->peak_x, .peak_y = h->peak_y, .peak_sky_row = h->peak_sky_row,
        .format_version = (uint8_t)h->version, .from_flash = true,
    };
    return everest_renderer_init(&assets) == ESP_OK ? &frame : NULL;
}

__attribute__((export_name("draw")))
uint16_t *draw(float dt, float fps)
{
    if (everest_renderer_is_zoomed() != !!frame.zoom) everest_renderer_toggle_zoom();
    everest_renderer_render_frame(pixels, &frame.pose, &frame.weather, dt, fps);
    return pixels;
}
