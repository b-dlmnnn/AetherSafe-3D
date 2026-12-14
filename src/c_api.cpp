#include "aethersafe/aethersafe.h"
#include "aethersafe/kernel.hpp"
#include <new>

struct as_kernel_context { aethersafe::SafetyWorldKernel impl; };

extern "C" {
size_t as_kernel_required_bytes(void) { return sizeof(as_kernel_context); }
as_kernel_t* as_kernel_init(void* buf, size_t sz) {
    if (!buf || sz < sizeof(as_kernel_context)) return nullptr;
    auto* ctx = new (buf) as_kernel_context(); ctx->impl.reset(); return ctx;
}
void as_kernel_step_motion(as_kernel_t* ctx, const as_ego_motion_t* m) { if (ctx && m) ctx->impl.stepMotion(*m); }
int  as_kernel_ingest(as_kernel_t* ctx, const as_observation_t* o) { return (ctx && o && ctx->impl.ingestObservation(*o)) ? 1 : 0; }
void as_kernel_evaluate(as_kernel_t* ctx, double v, as_diagnostics_t* d) { if (ctx && d) ctx->impl.evaluate(v, *d); }
size_t as_kernel_get_objects(const as_kernel_t* ctx, as_tracked_object_t* out, size_t max_c) { return ctx ? ctx->impl.exportObjects(out, max_c) : 0; }
}
