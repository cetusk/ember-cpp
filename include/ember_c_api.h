#ifndef EMBER_C_API_H
#define EMBER_C_API_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32) && defined(EMBER_API_SHARED)
#  if defined(EMBER_API_EXPORTS)
#    define EMBER_API __declspec(dllexport)
#  else
#    define EMBER_API __declspec(dllimport)
#  endif
#elif defined(__GNUC__) || defined(__clang__)
#  define EMBER_API __attribute__((visibility("default")))
#else
#  define EMBER_API
#endif

enum EmberOp {
  EMBER_OP_UNITE = 0,
  EMBER_OP_INTERSECT = 1,
  EMBER_OP_SUBTRACT = 2,
  EMBER_OP_XOR = 3,
  EMBER_OP_CUSTOM_MASK = 4
};

/* Pass as leaf_threshold to opt in to bounded adaptive high-valence pole escalation (default: 0 => strict L=25). */
#define EMBER_AUTO_LEAF_THRESHOLD (-1)

typedef struct EmberSession EmberSession;

typedef struct EmberRawMesh {
  const double* verts;  /* num_verts * 3 (x,y,z) */
  int32_t num_verts;
  const int32_t* tris;  /* num_tris * 3 (i0,i1,i2) */
  int32_t num_tris;
} EmberRawMesh;

typedef struct EmberStats {
  double total_ms;
  double quantize_ms;
  double compute_ms;
  double extract_ms;
  double gpu_pack_ms;
  double gpu_h2d_ms;
  double gpu_kernel_ms;
  double gpu_d2h_ms;
  double gpu_unpack_ms;
  double gpu_fallback_ms;
  int32_t used_gpu;
  int32_t gpu_leaves;
  int32_t gpu_fallback_leaves;
  int32_t exact_poly_count;
  int32_t exact_bound_count;
} EmberStats;

typedef struct EmberMeshResult {
  int32_t exit_code;      /* 0 == OK */
  double* verts;          /* num_verts * 3 */
  int32_t num_verts;
  int32_t* tris;          /* num_tris * 3 (exact fan-triangulated convex output polygons) */
  int32_t num_tris;
  int32_t* tri_mesh_ids;  /* num_tris: 0..dim-1 */
  int64_t* tri_orig_ids;  /* num_tris: 0-based face index inside source mesh */
  int32_t* tri_attr_ids;  /* num_tris: user attribute id (0 if omitted) */
  uint8_t* tri_flipped;   /* num_tris: 0 = original, 1 = flipped */
  uint8_t* exact_esoup;   /* lossless ESUP v1 binary exact soup (NULL unless want_exact_esoup != 0) */
  size_t exact_esoup_size;
  EmberStats stats;
  char error_msg[256];
} EmberMeshResult;

/* Create a persistent session. If use_gpu != 0 and CUDA is available, warms up the CUDA context once. */
EMBER_API EmberSession* ember_session_create(int use_gpu, int num_threads);

/* Destroy a session and release its resources. */
EMBER_API void ember_session_destroy(EmberSession* session);

/* Query whether this session has an active CUDA GPU backend. */
EMBER_API int ember_session_has_gpu(const EmberSession* session);

/* Return GPU device description string (empty string if CPU-only). */
EMBER_API const char* ember_session_gpu_name(const EmberSession* session);

/* Run a 2-input exact Boolean directly on in-memory float64/int32 triangle meshes. */
EMBER_API int ember_session_boolean_mesh(
    EmberSession* session, int op, const EmberRawMesh* mesh_a, const EmberRawMesh* mesh_b,
    const int32_t* attrs_a, const int32_t* attrs_b, int assume_nsi, int assume_nnc,
    int leaf_threshold, int max_depth, int want_exact_esoup, EmberMeshResult* out);

/* Run in-memory Iterated CSG (EMBER §6): exact ESUP v1 binary soup A op raw triangle mesh B
 * without re-quantizing A. */
EMBER_API int ember_session_boolean_esoup(
    EmberSession* session, int op, const uint8_t* soup_a, size_t soup_a_len,
    const EmberRawMesh* mesh_b, int assume_nsi, int assume_nnc, int leaf_threshold, int max_depth,
    int want_exact_esoup, EmberMeshResult* out);

/* Run a multi-input exact Boolean across 2..8 raw triangle meshes with face-attribute propagation. */
EMBER_API int ember_session_multi_boolean(
    EmberSession* session, int op, uint64_t custom_mask, int num_meshes,
    const EmberRawMesh* meshes, const int32_t* const* face_attrs, int leaf_threshold,
    int max_depth, int want_exact_esoup, EmberMeshResult* out);

/* Free all heap arrays inside an EmberMeshResult returned by the functions above. */
EMBER_API void ember_mesh_result_free(EmberMeshResult* result);

#ifdef __cplusplus
}
#endif

#endif  /* EMBER_C_API_H */
