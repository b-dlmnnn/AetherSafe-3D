#include "aethersafe/aethersafe.h"
#include "aethersafe/kernel.hpp"
#include <cstdint>
#include <new>

struct as_kernel_context {
    aethersafe::SafetyWorldKernel impl;
};

extern "C" {

size_t as_kernel_required_bytes(void) {
    return sizeof(as_kernel_context) + alignof(as_kernel_context);
}

as_kernel_t* as_kernel_init(void* preallocated_buffer, size_t buffer_size) {
    if (!preallocated_buffer) return nullptr;
    uintptr_t raw = reinterpret_cast<uintptr_t>(preallocated_buffer);
    uintptr_t aligned = (raw + alignof(as_kernel_context) - 1) & ~(uintptr_t(alignof(as_kernel_context) - 1));
    size_t offset = static_cast<size_t>(aligned - raw);
    if (buffer_size < offset + sizeof(as_kernel_context)) return nullptr;
    auto* ctx = new (reinterpret_cast<void*>(aligned)) as_kernel_context();
    ctx->impl.reset();
    return ctx;
}

void as_kernel_set_lane(as_kernel_t* ctx, const as_lane_corridor_t* lane) {
    if (ctx && lane) ctx->impl.setLaneCorridor(*lane);
}

void as_kernel_set_surface(as_kernel_t* ctx, const as_road_surface_t* surface) {
    if (ctx && surface) ctx->impl.setRoadSurface(*surface);
}

void as_kernel_step_motion(as_kernel_t* ctx, const as_ego_motion_t* motion) {
    if (ctx && motion) ctx->impl.stepMotion(*motion);
}

double as_kernel_ingest_penumbra(as_kernel_t* ctx, const double* luminance_profile, size_t count) {
    return ctx ? ctx->impl.ingestPenumbraProfile(luminance_profile, count) : 0.0;
}

int as_kernel_ingest(as_kernel_t* ctx, const as_observation_t* obs) {
    return (ctx && obs && ctx->impl.ingestObservation(*obs)) ? 1 : 0;
}

void as_kernel_evaluate(as_kernel_t* ctx, double ego_speed_mps, as_diagnostics_t* out_diag) {
    if (ctx && out_diag) ctx->impl.evaluate(ego_speed_mps, *out_diag);
}

size_t as_kernel_get_objects(const as_kernel_t* ctx, as_tracked_object_t* out_array, size_t max_count) {
    return ctx ? ctx->impl.exportObjects(out_array, max_count) : 0;
}

}
