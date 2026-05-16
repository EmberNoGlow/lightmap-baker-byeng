#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <float.h>
#include <stdint.h>

#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define MAX(a, b) ((a) > (b) ? (a) : (b))
#define EPS 1e-8
#define RAY_EPS 1e-4

typedef struct {
    float x, y, z;
} Vec3;

typedef struct {
    float u, v;
} Vec2;

typedef struct {
    int v0, v1, v2;
} TriIndices;

typedef struct {
    int vt0, vt1, vt2;
} TriUVIndices;

typedef struct {
    int vn0, vn1, vn2;
} TriNormalIndices;

typedef struct {
    TriIndices vi;
    TriUVIndices vti;
    TriNormalIndices vni;
} Triangle;

typedef struct {
    Vec3 mn, mx;
} AABB;

typedef struct {
    Vec3 pos, dir;
    Vec3 color;
    float intensity;
    int type; // 0 = point, 1 = directional
} Light;

typedef struct {
    Vec3 *verts;
    Vec3 *norms;
    Vec2 *uvs;
    Triangle *tris;
    AABB *aabbs;
    int vert_count, norm_count, uv_count, tri_count;
} Mesh;

// --- Math ---
static inline float dot(Vec3 a, Vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static inline Vec3 cross(Vec3 a, Vec3 b) {
    return (Vec3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

static inline float len(Vec3 v) {
    return sqrtf(dot(v, v));
}

static inline Vec3 normalize(Vec3 v) {
    float n = len(v);
    if (n > 1e-12f) {
        return (Vec3){v.x / n, v.y / n, v.z / n};
    }
    return v;
}

static inline Vec3 add(Vec3 a, Vec3 b) {
    return (Vec3){a.x + b.x, a.y + b.y, a.z + b.z};
}

static inline Vec3 sub(Vec3 a, Vec3 b) {
    return (Vec3){a.x - b.x, a.y - b.y, a.z - b.z};
}

static inline Vec3 mul(Vec3 v, float s) {
    return (Vec3){v.x * s, v.y * s, v.z * s};
}

static inline Vec3 mulv(Vec3 a, Vec3 b) {
    return (Vec3){a.x * b.x, a.y * b.y, a.z * b.z};
}

// --- Barycentric ---
static int barycentric(Vec3 pt, Vec3 a, Vec3 b, Vec3 c, float *u, float *v, float *w) {
    Vec3 v0 = sub(b, a), v1 = sub(c, a), v2 = sub(pt, a);
    float d00 = dot(v0, v0), d01 = dot(v0, v1), d11 = dot(v1, v1);
    float d20 = dot(v2, v0), d21 = dot(v2, v1);
    float denom = d00 * d11 - d01 * d01;
    if (fabsf(denom) < 1e-12f) return 0;
    *v = (d11 * d20 - d01 * d21) / denom;
    *w = (d00 * d21 - d01 * d20) / denom;
    *u = 1.0f - *v - *w;
    return 1;
}

static inline float edge_function(Vec2 a, Vec2 b, Vec2 p) {
    return (p.u - a.u) * (b.v - a.v) -
           (p.v - a.v) * (b.u - a.u);
}

// --- Ray-triangle (Moller-Trumbore) ---
static int intersect_tri(Vec3 orig, Vec3 dir, Vec3 a, Vec3 b, Vec3 c, float *t_out, float *u_out, float *v_out) {
    Vec3 edge1 = sub(b, a), edge2 = sub(c, a);
    Vec3 h = cross(dir, edge2);
    float a_dot = dot(edge1, h);
    if (-EPS < a_dot && a_dot < EPS) return 0;
    float f = 1.0f / a_dot;
    Vec3 s = sub(orig, a);
    float u = f * dot(s, h);
    if (u < 0.0f || u > 1.0f) return 0;
    Vec3 q = cross(s, edge1);
    float v = f * dot(dir, q);
    if (v < 0.0f || u + v > 1.0f) return 0;
    float t = f * dot(edge2, q);
    if (t > EPS) {
        *t_out = t;
        *u_out = u;
        *v_out = v;
        return 1;
    }
    return 0;
}

// --- AABB ---
static AABB compute_tri_aabb(Vec3 a, Vec3 b, Vec3 c) {
    AABB aabb;
    aabb.mn.x = MIN(MIN(a.x, b.x), c.x);
    aabb.mn.y = MIN(MIN(a.y, b.y), c.y);
    aabb.mn.z = MIN(MIN(a.z, b.z), c.z);
    aabb.mx.x = MAX(MAX(a.x, b.x), c.x);
    aabb.mx.y = MAX(MAX(a.y, b.y), c.y);
    aabb.mx.z = MAX(MAX(a.z, b.z), c.z);
    return aabb;
}

static int ray_aabb_intersect(Vec3 orig, Vec3 dir, Vec3 mn, Vec3 mx) {
    float tmin = -FLT_MAX;
    float tmax = FLT_MAX;

    // X
    if (fabsf(dir.x) < 1e-8f) {
        if (orig.x < mn.x || orig.x > mx.x)
            return 0;
    } else {
        float ood = 1.0f / dir.x;
        float t1 = (mn.x - orig.x) * ood;
        float t2 = (mx.x - orig.x) * ood;
        if (t1 > t2) {
            float tmp = t1;
            t1 = t2;
            t2 = tmp;
        }
        tmin = MAX(tmin, t1);
        tmax = MIN(tmax, t2);
    }

    // Y
    if (fabsf(dir.y) < 1e-8f) {
        if (orig.y < mn.y || orig.y > mx.y)
            return 0;
    } else {
        float ood = 1.0f / dir.y;
        float t1 = (mn.y - orig.y) * ood;
        float t2 = (mx.y - orig.y) * ood;
        if (t1 > t2) {
            float tmp = t1;
            t1 = t2;
            t2 = tmp;
        }
        tmin = MAX(tmin, t1);
        tmax = MIN(tmax, t2);
    }

    // Z
    if (fabsf(dir.z) < 1e-8f) {
        if (orig.z < mn.z || orig.z > mx.z)
            return 0;
    } else {
        float ood = 1.0f / dir.z;
        float t1 = (mn.z - orig.z) * ood;
        float t2 = (mx.z - orig.z) * ood;
        if (t1 > t2) {
            float tmp = t1;
            t1 = t2;
            t2 = tmp;
        }
        tmin = MAX(tmin, t1);
        tmax = MIN(tmax, t2);
    }

    return tmax >= MAX(tmin, 0.0f);
}

// OBJ Loader
Mesh* load_obj(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) return NULL;
    
    Mesh *mesh = (Mesh*)malloc(sizeof(Mesh));
    if (!mesh) { fclose(f); return NULL; }

    const int CAP = 100000;
    mesh->verts = (Vec3*)malloc(sizeof(Vec3) * CAP);
    mesh->norms = (Vec3*)malloc(sizeof(Vec3) * CAP);
    mesh->uvs = (Vec2*)malloc(sizeof(Vec2) * CAP);
    mesh->tris = (Triangle*)malloc(sizeof(Triangle) * CAP);
    mesh->aabbs = NULL;
    if (!mesh->verts || !mesh->norms || !mesh->uvs || !mesh->tris) {
        free(mesh->verts); free(mesh->norms); free(mesh->uvs); free(mesh->tris); free(mesh);
        fclose(f);
        return NULL;
    }
    
    mesh->vert_count = mesh->norm_count = mesh->uv_count = mesh->tri_count = 0;
    
    char line[512];
    while (fgets(line, sizeof(line), f)) {
        if (line[0] == 'v' && line[1] == ' ') {
            float x, y, z;
            if (sscanf(line + 2, "%f %f %f", &x, &y, &z) == 3) {
                if (mesh->vert_count < CAP) mesh->verts[mesh->vert_count++] = (Vec3){x, y, z};
            }
        } else if (line[0] == 'v' && line[1] == 'n') {
            float x, y, z;
            if (sscanf(line + 3, "%f %f %f", &x, &y, &z) == 3) {
                if (mesh->norm_count < CAP) mesh->norms[mesh->norm_count++] = (Vec3){x, y, z};
            }
        } else if (line[0] == 'v' && line[1] == 't') {
            float u, v;
            if (sscanf(line + 3, "%f %f", &u, &v) >= 1) {
                if (mesh->uv_count < CAP) mesh->uvs[mesh->uv_count++] = (Vec2){u, v};
            }
        } else if (line[0] == 'f' && line[1] == ' ') {
            int vs[8], vts[8], vns[8];
            int count = 0;
            char *p = line + 2;
            while (*p && *p != '\n' && count < 8) {
                // skip leading spaces
                while (*p == ' ') p++;
                if (!*p || *p == '\n') break;

                int consumed = 0;
                int a=0,b=0,c=0;
                // try v/vt/vn
                if (sscanf(p, "%d/%d/%d%n", &a, &b, &c, &consumed) == 3) {
                    vs[count] = a - 1;
                    vts[count] = b - 1;
                    vns[count] = c - 1;
                    p += consumed;
                    count++;
                    continue;
                }
                // try v//vn
                consumed = 0;
                if (sscanf(p, "%d//%d%n", &a, &c, &consumed) == 2) {
                    vs[count] = a - 1;
                    vts[count] = -1;
                    vns[count] = c - 1;
                    p += consumed;
                    count++;
                    continue;
                }
                // try v/vt
                consumed = 0;
                if (sscanf(p, "%d/%d%n", &a, &b, &consumed) == 2) {
                    vs[count] = a - 1;
                    vts[count] = b - 1;
                    vns[count] = -1;
                    p += consumed;
                    count++;
                    continue;
                }
                // try v
                consumed = 0;
                if (sscanf(p, "%d%n", &a, &consumed) == 1) {
                    vs[count] = a - 1;
                    vts[count] = -1;
                    vns[count] = -1;
                    p += consumed;
                    count++;
                    continue;
                }
                // if none matched, skip token
                while (*p && *p != ' ' && *p != '\n') p++;
            }

            if (count >= 3) {
                // triangulate polygon fan
                for (int i = 1; i < count - 1; i++) {
                    Triangle tri;
                    tri.vi.v0 = vs[0]; tri.vi.v1 = vs[i]; tri.vi.v2 = vs[i + 1];
                    tri.vti.vt0 = vts[0]; tri.vti.vt1 = vts[i]; tri.vti.vt2 = vts[i + 1];
                    tri.vni.vn0 = vns[0]; tri.vni.vn1 = vns[i]; tri.vni.vn2 = vns[i + 1];
                    if (mesh->tri_count < CAP) mesh->tris[mesh->tri_count++] = tri;
                }
            }
        }
    }
    fclose(f);
    
    // Compute AABBs
    if (mesh->tri_count > 0) {
        mesh->aabbs = (AABB*)malloc(sizeof(AABB) * mesh->tri_count);
        if (!mesh->aabbs) {
            free(mesh->verts); free(mesh->norms); free(mesh->uvs); free(mesh->tris); free(mesh);
            return NULL;
        }
        for (int i = 0; i < mesh->tri_count; i++) {
            Triangle tri = mesh->tris[i];
            Vec3 a = mesh->verts[tri.vi.v0];
            Vec3 b = mesh->verts[tri.vi.v1];
            Vec3 c = mesh->verts[tri.vi.v2];
            mesh->aabbs[i] = compute_tri_aabb(a, b, c);
        }
    } else {
        mesh->aabbs = NULL;
    }
    
    return mesh;
}

void free_mesh(Mesh *mesh) {
    if (!mesh) return;
    free(mesh->verts);
    free(mesh->norms);
    free(mesh->uvs);
    free(mesh->tris);
    free(mesh->aabbs);
    free(mesh);
}

// Rasterization
typedef struct {
    int *tri_buf;
    float *bary_buf;
    int w, h;
} RasterData;

RasterData* rasterize_uv(Mesh *mesh, int size) {
    RasterData *rd = malloc(sizeof(RasterData));
    if (!rd) return NULL;

    rd->w = rd->h = size;

    rd->tri_buf = malloc(sizeof(int) * size * size);
    rd->bary_buf = malloc(sizeof(float) * size * size * 3);

    if (!rd->tri_buf || !rd->bary_buf) {
        free(rd->tri_buf);
        free(rd->bary_buf);
        free(rd);
        return NULL;
    }

    for (int i = 0; i < size * size; i++) {
        rd->tri_buf[i] = -1;
    }

    const float EDGE_EPS = -0.01f;

    for (int ti = 0; ti < mesh->tri_count; ti++) {
        Triangle tri = mesh->tris[ti];

        if (tri.vti.vt0 < 0 ||
            tri.vti.vt1 < 0 ||
            tri.vti.vt2 < 0)
            continue;

        Vec2 v0 = mesh->uvs[tri.vti.vt0];
        Vec2 v1 = mesh->uvs[tri.vti.vt1];
        Vec2 v2 = mesh->uvs[tri.vti.vt2];

        // UV -> texel space
        v0.u *= size;
        v0.v *= size;

        v1.u *= size;
        v1.v *= size;

        v2.u *= size;
        v2.v *= size;

        float min_u = floorf(MIN(MIN(v0.u, v1.u), v2.u));
        float max_u = ceilf (MAX(MAX(v0.u, v1.u), v2.u));

        float min_v = floorf(MIN(MIN(v0.v, v1.v), v2.v));
        float max_v = ceilf (MAX(MAX(v0.v, v1.v), v2.v));

        int minx = MAX((int)min_u, 0);
        int maxx = MIN((int)ceilf(max_u) - 1, size - 1);

        int miny = MAX((int)min_v, 0);
        int maxy = MIN((int)ceilf(max_v) - 1, size - 1);

        float area = edge_function(v0, v1, v2);

        if (fabsf(area) < 1e-12f)
            continue;

        for (int y = miny; y <= maxy; y++) {
            for (int x = minx; x <= maxx; x++) {

                Vec2 p = {
                    x + 0.5f,
                    y + 0.5f
                };

                float w0 = edge_function(v1, v2, p);
                float w1 = edge_function(v2, v0, p);
                float w2 = edge_function(v0, v1, p);

                // accept both CW and CCW
                int inside =
                    (w0 >= EDGE_EPS &&
                     w1 >= EDGE_EPS &&
                     w2 >= EDGE_EPS) ||

                    (w0 <= -EDGE_EPS &&
                     w1 <= -EDGE_EPS &&
                     w2 <= -EDGE_EPS);

                if (!inside)
                    continue;

                // normalized barycentrics
                w0 /= area;
                w1 /= area;
                w2 /= area;

                w0 = MAX(0.0f, MIN(1.0f, w0));
                w1 = MAX(0.0f, MIN(1.0f, w1));
                w2 = MAX(0.0f, MIN(1.0f, w2));

                int idx = y * size + x;

                rd->tri_buf[idx] = ti;

                rd->bary_buf[idx * 3 + 0] = w0;
                rd->bary_buf[idx * 3 + 1] = w1;
                rd->bary_buf[idx * 3 + 2] = w2;
            }
        }
    }

    return rd;
}

void free_raster_data(RasterData *rd) {
    if (!rd) return;
    free(rd->tri_buf);
    free(rd->bary_buf);
    free(rd);
}

// Occlusion test
static int is_occluded(Vec3 orig, Vec3 dir, Mesh *mesh, int skip_ti, float max_dist) {
    for (int ti = 0; ti < mesh->tri_count; ti++) {
        if (ti == skip_ti) continue;
        
        if (!ray_aabb_intersect(orig, dir, mesh->aabbs[ti].mn, mesh->aabbs[ti].mx)) {
            continue;
        }
        
        Triangle tri = mesh->tris[ti];
        Vec3 a = mesh->verts[tri.vi.v0];
        Vec3 b = mesh->verts[tri.vi.v1];
        Vec3 c = mesh->verts[tri.vi.v2];
        
        float t, u, v;
        if (intersect_tri(orig, dir, a, b, c, &t, &u, &v)) {
            if (t < max_dist) return 1;
        }
    }
    return 0;
}



static float radical_inverse_vdc(uint32_t bits) {
    bits = (bits << 16u) | (bits >> 16u);
    bits = ((bits & 0x55555555u) << 1u)  | ((bits & 0xAAAAAAAAu) >> 1u);
    bits = ((bits & 0x33333333u) << 2u)  | ((bits & 0xCCCCCCCCu) >> 2u);
    bits = ((bits & 0x0F0F0F0Fu) << 4u)  | ((bits & 0xF0F0F0F0u) >> 4u);
    bits = ((bits & 0x00FF00FFu) << 8u)  | ((bits & 0xFF00FF00u) >> 8u);
    return (float)bits * 2.3283064365386963e-10f; // 1 / 2^32
}

static void hammersley_2d(int i, int n, float *u, float *v) {
    *u = ((float)i + 0.5f) / (float)n;          // stratified in x
    *v = radical_inverse_vdc((uint32_t)i);      // low-discrepancy in y
}

// cosine-weighted hemisphere sample (z = up)
static Vec3 sample_hemisphere_cosine(float u, float v) {
    float phi = 2.0f * 3.14159265f * v;
    float cos_theta = sqrtf(1.0f - u);          // cosine-weighted
    float sin_theta = sqrtf(1.0f - cos_theta * cos_theta);

    float x = cosf(phi) * sin_theta;
    float y = sinf(phi) * sin_theta;
    float z = cos_theta;

    return (Vec3){x, y, z};
}

static float soft_shadow(Vec3 pos, Vec3 nrm, Mesh *mesh, Light L, Vec3 toL, float max_dist, int shadow_samples, float light_radius, int is_dir) {
    float vis = 0.0f;
    Vec3 base_dir = is_dir ? mul(L.dir, -1.0f) : normalize(toL);

    for (int i = 0; i < shadow_samples; i++) {
        float u, v;
        hammersley_2d(i, shadow_samples, &u, &v);
        float phi = 2.0f * 3.14159265f * u;
        float r = light_radius * sqrtf(v);

        Vec3 up = (fabsf(base_dir.z) < 0.999f) ? (Vec3){0, 0, 1} : (Vec3){1, 0, 0};
        Vec3 tangent = normalize(cross(up, base_dir));
        Vec3 bitangent = cross(base_dir, tangent);

        Vec3 jitter = add(mul(tangent, r * cosf(phi)), mul(bitangent, r * sinf(phi)));
        Vec3 dir = normalize(add(base_dir, jitter));

        if (!is_occluded(add(pos, mul(nrm, RAY_EPS)), dir, mesh, -1, max_dist))
            vis += 1.0f;
    }
    return vis / (float)shadow_samples;
}

#define AO_RADIUS 1.0f

// --- AO with Hammersley, exponential falloff, bent normal ---
static float compute_ao(Vec3 pos, Vec3 nrm, Mesh *mesh, int ao_samples, Vec3 *out_bent_normal) {
    if (ao_samples <= 0) {
        if (out_bent_normal) *out_bent_normal = nrm;
        return 1.0f;
    }

    nrm = normalize(nrm);

    // build local frame
    Vec3 up = (fabsf(nrm.z) < 0.999f) ? (Vec3){0.0f, 0.0f, 1.0f} : (Vec3){1.0f, 0.0f, 0.0f};
    Vec3 tangent   = normalize(cross(up, nrm));
    Vec3 bitangent = cross(nrm, tangent);

    float occ = 0.0f;
    Vec3 bent_dir = (Vec3){0.0f, 0.0f, 0.0f};
    int unoccluded_count = 0;

    const float falloff = AO_RADIUS * 0.5f;   // tweak to taste
    const float inv_falloff = 1.0f / falloff;

    Vec3 origin = add(pos, mul(nrm, RAY_EPS));

    for (int i = 0; i < ao_samples; i++) {
        float u, v;
        hammersley_2d(i, ao_samples, &u, &v);

        // local hemisphere direction
        Vec3 h = sample_hemisphere_cosine(u, v);

        // to world space
        Vec3 dir = add(
                        add(mul(tangent,   h.x),
                            mul(bitangent, h.y)),
                        mul(nrm,          h.z));
        dir = normalize(dir);

        float t_hit = AO_RADIUS;
        int hit = 0;

        for (int ti = 0; ti < mesh->tri_count; ti++) {
            if (!ray_aabb_intersect(origin, dir, mesh->aabbs[ti].mn, mesh->aabbs[ti].mx))
                continue;

            Triangle tri = mesh->tris[ti];
            Vec3 a = mesh->verts[tri.vi.v0];
            Vec3 b = mesh->verts[tri.vi.v1];
            Vec3 c = mesh->verts[tri.vi.v2];

            float t, uu, vv;
            if (intersect_tri(origin, dir, a, b, c, &t, &uu, &vv) && t < t_hit) {
                t_hit = t;
                hit = 1;
            }
        }

        if (hit) {
            // exponential falloff: closer hits = stronger occlusion
            float w = expf(-t_hit * inv_falloff);
            occ += w;
        } else {
            // unoccluded: contributes to bent normal
            bent_dir = add(bent_dir, dir);
            unoccluded_count++;
        }
    }

    float ao = 1.0f - occ / (float)ao_samples;

    if (out_bent_normal) {
        if (unoccluded_count > 0) {
            *out_bent_normal = normalize(bent_dir);
        } else {
            *out_bent_normal = nrm;
        }
    }

    return ao;
}

// Lighting
static Vec3 shade_point(Vec3 pos, Vec3 nrm, Mesh *mesh, Light *lights, int light_count, int shadow_samples, float light_radius) {
    Vec3 color = {0, 0, 0};
    
    for (int li = 0; li < light_count; li++) {
        Light L = lights[li];
        if (L.type == 0) { // point
            Vec3 toL = sub(L.pos, pos);
            float dist = len(toL);
            float diff = MAX(0.0f, dot(nrm, normalize(toL)));
            float att = L.intensity / (dist * dist + 1e-6f);

            float vis = soft_shadow(pos, nrm, mesh, L, toL, dist - RAY_EPS, shadow_samples, light_radius, 0);
            float s = diff * att * vis;
            color = add(color, mulv(L.color, (Vec3){s, s, s}));
        } else { // directional
            Vec3 toL = normalize(mul(L.dir, -1.0f));
            float diff = MAX(0.0f, dot(nrm, toL));

            float vis = soft_shadow(pos, nrm, mesh, L, toL, 1e9f, shadow_samples, light_radius, 1);
            float s = diff * L.intensity * vis;
            color = add(color, mulv(L.color, (Vec3){s, s, s}));
        }
    }
    
    // I've been working on an AO implementation, 
    // but it doesn't make a huge difference to the map's quality,
    // so I'll leave it here. Add 'int ao_samples' as an argument.
    //float ao = compute_ao(pos, nrm, mesh, ao_samples, NULL);
    //color = mul(color, ao);
    
    // Gamma correction
    color.x = powf(MAX(0.0f, MIN(1.0f, color.x)), 1.0f / 2.2f);
    color.y = powf(MAX(0.0f, MIN(1.0f, color.y)), 1.0f / 2.2f);
    color.z = powf(MAX(0.0f, MIN(1.0f, color.z)), 1.0f / 2.2f);
    
    return color;
}


void dilate_lightmap(float *img, int *mask, int size, int iterations) {
    int pixels = size * size;

    float *tmp = malloc(sizeof(float) * pixels * 3);
    int *tmp_mask = malloc(sizeof(int) * pixels);

    if (!tmp || !tmp_mask) {
        free(tmp);
        free(tmp_mask);
        return;
    }

    memcpy(tmp, img, sizeof(float) * pixels * 3);
    memcpy(tmp_mask, mask, sizeof(int) * pixels);

    const int offs[8][2] = {
        {-1,-1}, {0,-1}, {1,-1},
        {-1, 0},         {1, 0},
        {-1, 1}, {0, 1}, {1, 1}
    };

    for (int it = 0; it < iterations; it++) {

        memcpy(tmp, img, sizeof(float) * pixels * 3);
        memcpy(tmp_mask, mask, sizeof(int) * pixels);

        for (int y = 0; y < size; y++) {
            for (int x = 0; x < size; x++) {

                int idx = y * size + x;

                // already valid
                if (mask[idx] >= 0)
                    continue;

                int found = 0;

                for (int k = 0; k < 8; k++) {
                    int nx = x + offs[k][0];
                    int ny = y + offs[k][1];

                    if (nx < 0 || ny < 0 || nx >= size || ny >= size)
                        continue;

                    int nidx = ny * size + nx;

                    if (mask[nidx] >= 0) {

                        tmp[idx * 3 + 0] = img[nidx * 3 + 0];
                        tmp[idx * 3 + 1] = img[nidx * 3 + 1];
                        tmp[idx * 3 + 2] = img[nidx * 3 + 2];

                        tmp_mask[idx] = 1;

                        found = 1;
                        break;
                    }
                }
            }
        }

        memcpy(img, tmp, sizeof(float) * pixels * 3);
        memcpy(mask, tmp_mask, sizeof(int) * pixels);
    }

    free(tmp);
    free(tmp_mask);
}


// Main bake function (to be called from Python)
void bake_lightmap(const char *obj_path, float *out_image, int size, int shadow_samples, float light_radius, Light *lights, int light_count, int dilation_iterations) {
    Mesh *mesh = load_obj(obj_path);
    if (!mesh) {
        printf("Error: failed to load OBJ\n");
        return;
    }
    if (mesh->uv_count == 0) {
        printf("Error: OBJ has no UVs\n");
        free_mesh(mesh);
        return;
    }
    
    printf("Rasterizing UVs...\n");
    RasterData *rd = rasterize_uv(mesh, size);
    if (!rd) {
        printf("Error: rasterization failed\n");
        free_mesh(mesh);
        return;
    }
    
    printf("Baking lightmap (%d x %d)...\n", size, size);
    for (int y = 0; y < size; y++) {
        for (int x = 0; x < size; x++) {
            int idx = y * size + x;
            int ti = rd->tri_buf[idx];
            
            if (ti < 0) {
                out_image[idx * 3] = out_image[idx * 3 + 1] = out_image[idx * 3 + 2] = 0.0f;
                continue;
            }
            
            float u = rd->bary_buf[idx * 3];
            float v = rd->bary_buf[idx * 3 + 1];
            float w = rd->bary_buf[idx * 3 + 2];
            
            Triangle tri = mesh->tris[ti];
            Vec3 a = mesh->verts[tri.vi.v0];
            Vec3 b = mesh->verts[tri.vi.v1];
            Vec3 c = mesh->verts[tri.vi.v2];
            
            Vec3 pos = add(add(mul(a, u), mul(b, v)), mul(c, w));

            Vec3 nrm;
            if (tri.vni.vn0 >= 0 && tri.vni.vn1 >= 0 && tri.vni.vn2 >= 0) {
                Vec3 na = mesh->norms[tri.vni.vn0];
                Vec3 nb = mesh->norms[tri.vni.vn1];
                Vec3 nc = mesh->norms[tri.vni.vn2];
                nrm = normalize(add(add(mul(na, u), mul(nb, v)), mul(nc, w)));
            } else {
                Vec3 ea = sub(b, a);
                Vec3 eb = sub(c, a);
                nrm = normalize(cross(ea, eb));
            }
            
            Vec3 col = shade_point(pos, nrm, mesh, lights, light_count, shadow_samples, light_radius);;
            out_image[idx * 3] = col.x;
            out_image[idx * 3 + 1] = col.y;
            out_image[idx * 3 + 2] = col.z;
        }
        if ((y + 1) % 10 == 0) {
            printf("  %d/%d rows\n", y + 1, size);
        }
    }

    printf("Dilating...\n");
    dilate_lightmap(out_image, rd->tri_buf, size, dilation_iterations);
    
    printf("Cleanup...\n");
    free_raster_data(rd);
    free_mesh(mesh);
}
