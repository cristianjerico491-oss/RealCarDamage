#include <mod/aml.h>
#include <mod/logger.h>
#include <cmath>
#include <cstdint>

// Pointer lokal interface AML & Logger (bebas error U aml)
IAML* aml = nullptr;
ILogger* logger = nullptr;
extern "C" void* GetInterface(const char* name);

extern "C" __attribute__((visibility("default"))) const char* __GetModInfo()
{
    return "net.custom.vertexdent|VertexCarDent|1.0|CustomAuthor";
}

// Struktur matematika dasar RenderWare GTA SA
struct RwV3d {
    float x, y, z;
};

struct RwMatrix {
    RwV3d right;   uint32_t flags;
    RwV3d up;      uint32_t pad1;
    RwV3d at;      uint32_t pad2;
    RwV3d pos;     uint32_t pad3;
};

// Struktur internal RpGeometry & RpMorphTarget RenderWare
struct RpMorphTarget {
    void* parentGeom;
    RwV3d boundingSphereCenter;
    float boundingSphereRadius;
    RwV3d* verts;
    RwV3d* normals;
};

struct RpGeometry {
    uint8_t objectType;
    uint8_t flags;
    uint16_t lockedSinceLastInst;
    int32_t refCount;
    int32_t numTriangles;
    int32_t numVertices;
    int32_t numMorphTargets;
    int32_t numTexCoordSets;
    void* triangles;
    void* preLitLum;
    void* texCoords[8];
    void* mesh;
    void* resEntry;
    RpMorphTarget* morphTarget;
};

struct RpAtomic {
    uint8_t pad[0x34];
    RpGeometry* geometry;
};

// Data benturan yang dikirim ke callback atomic
struct DentParams {
    RwV3d localHitPos;
    RwV3d localPushDir;
    float radius;
    float depth;
};

void* hGTASA = nullptr;

// Pointer fungsi RenderWare asli di libGTASA.so
void* (*RpClumpForAllAtomics_Orig)(void* clump, void* (*callback)(RpAtomic*, void*), void* data) = nullptr;
void* (*RpGeometryLock_Orig)(RpGeometry* geometry, int lockMode) = nullptr;
void* (*RpGeometryUnlock_Orig)(RpGeometry* geometry) = nullptr;

// Callback untuk memodifikasi vertex setiap bagian bodi mobil (atomic)
RpAtomic* DeformAtomicCallback(RpAtomic* atomic, void* data)
{
    if (!atomic || !atomic->geometry || !data) return atomic;

    RpGeometry* geom = atomic->geometry;
    // Abaikan bagian kecil seperti roda/baut (biasanya < 35 vertex) atau objek ekstrem besar
    if (geom->numVertices < 35 || geom->numVertices > 15000 || !geom->morphTarget) return atomic;

    // Pastikan vertex bisa ditulis (bukan geometri statis terkunci)
    if (RpGeometryLock_Orig) RpGeometryLock_Orig(geom, 0x01); // rwGEOMETRYLOCKVERTICES

    RwV3d* verts = geom->morphTarget[0].verts;
    if (verts)
    {
        DentParams* params = (DentParams*)data;
        float radSq = params->radius * params->radius;

        for (int i = 0; i < geom->numVertices; i++)
        {
            float dx = verts[i].x - params->localHitPos.x;
            float dy = verts[i].y - params->localHitPos.y;
            float dz = verts[i].z - params->localHitPos.z;
            float distSq = dx * dx + dy * dy + dz * dz;

            // Jika titik poligon berada di dalam radius tabrakan
            if (distSq < radSq)
            {
                float dist = std::sqrt(distSq);
                // Kurva penyok halus (paling dalam di titik tengah tumbukan)
                float factor = 1.0f - (dist / params->radius);
                factor = factor * factor;

                // Dorong vertex ke dalam sesuai arah benturan dan ke arah pusat mobil
                verts[i].x += (params->localPushDir.x * 0.7f - verts[i].x * 0.15f) * params->depth * factor;
                verts[i].y += (params->localPushDir.y * 0.7f - verts[i].y * 0.15f) * params->depth * factor;
                verts[i].z += (params->localPushDir.z * 0.5f) * params->depth * factor;
            }
        }
    }

    if (RpGeometryUnlock_Orig) RpGeometryUnlock_Orig(geom);
    return atomic;
}

// Hook CAutomobile::VehicleDamage
void (*CAutomobile_VehicleDamage_Orig)(void* self, float damageIntensity, unsigned short component, void* damager, RwV3d* vecCoors, RwV3d* vecDir, int weapon);

void CAutomobile_VehicleDamage_Hook(void* self, float damageIntensity, unsigned short component, void* damager, RwV3d* vecCoors, RwV3d* vecDir, int weapon)
{
    bool isGunshot = (weapon >= 22 && weapon <= 34);

    // Jalankan deformasi vertex jika benturan cukup keras dan titik koordinat valid
    if (self && vecCoors && damageIntensity > 8.0f && !isGunshot && RpClumpForAllAtomics_Orig)
    {
        // Ambil m_matrix (offset +0x14 pada CEntity ARM32) dan m_pRwObject (offset +0x18)
        RwMatrix* mat = *(RwMatrix**)((uintptr_t)self + 0x14);
        void* rwClump = *(void**)((uintptr_t)self + 0x18);

        if (mat && rwClump)
        {
            // Konversi titik tabrakan dunia (World Space) ke koordinat lokal mobil (Local Space)
            float relX = vecCoors->x - mat->pos.x;
            float relY = vecCoors->y - mat->pos.y;
            float relZ = vecCoors->z - mat->pos.z;

            DentParams params;
            params.localHitPos.x = relX * mat->right.x + relY * mat->right.y + relZ * mat->right.z;
            params.localHitPos.y = relX * mat->up.x    + relY * mat->up.y    + relZ * mat->up.z;
            params.localHitPos.z = relX * mat->at.x    + relY * mat->at.y    + relZ * mat->at.z;

            // Tentukan arah dorongan penyok ke dalam bodi mobil
            if (vecDir)
            {
                params.localPushDir.x = vecDir->x * mat->right.x + vecDir->y * mat->right.y + vecDir->z * mat->right.z;
                params.localPushDir.y = vecDir->x * mat->up.x    + vecDir->y * mat->up.y    + vecDir->z * mat->up.z;
                params.localPushDir.z = vecDir->x * mat->at.x    + vecDir->y * mat->at.y    + vecDir->z * mat->at.z;
            }
            else
            {
                // Jika vecDir kosong, dorong mengarah ke titik pusat mobil (0,0,0)
                float len = std::sqrt(params.localHitPos.x * params.localHitPos.x + params.localHitPos.y * params.localHitPos.y + params.localHitPos.z * params.localHitPos.z);
                if (len > 0.01f)
                {
                    params.localPushDir.x = -params.localHitPos.x / len;
                    params.localPushDir.y = -params.localHitPos.y / len;
                    params.localPushDir.z = -params.localHitPos.z / len;
                }
                else
                {
                    params.localPushDir = {0.0f, -1.0f, 0.0f};
                }
            }

            // Hitung kedalaman penyok berdasarkan kekuatan tabrakan (dibatasi agar tidak tembus ekstrem)
            float depth = damageIntensity * 0.0022f;
            if (depth > 0.35f) depth = 0.35f;

            params.radius = 0.90f; // Radius area bodi yang ikut melengkung (0.9 meter)
            params.depth  = depth;

            // Terapkan deformasi ke seluruh mesh mobil
            RpClumpForAllAtomics_Orig(rwClump, DeformAtomicCallback, &params);
        }
    }

    // Tetap panggil fungsi asli game agar suara tabrakan, percikan api, dan kerusakan mesin berjalan normal
    CAutomobile_VehicleDamage_Orig(self, damageIntensity, component, damager, vecCoors, vecDir, weapon);
}

extern "C" __attribute__((visibility("default"))) void OnModLoad()
{
    aml = (IAML*)GetInterface("AMLInterface");
    logger = (ILogger*)GetInterface("LogInterface");

    if (!aml) return;

    if (logger)
    {
        logger->SetTag("VertexCarDent");
    }

    hGTASA = aml->GetLibHandle("libGTASA.so");
    if (!hGTASA) return;

    // Ambil fungsi RenderWare asli dari libGTASA.so
    RpClumpForAllAtomics_Orig = (void* (*)(void*, void* (*)(RpAtomic*, void*), void*))aml->GetSym(hGTASA, "_Z20RpClumpForAllAtomicsP7RpClumpPFP8RpAtomicS2_PvES3_");
    RpGeometryLock_Orig       = (void* (*)(RpGeometry*, int))aml->GetSym(hGTASA, "_Z14RpGeometryLockP10RpGeometryi");
    RpGeometryUnlock_Orig     = (void* (*)(RpGeometry*))aml->GetSym(hGTASA, "_Z16RpGeometryUnlockP10RpGeometry");

    uintptr_t symVehicleDamage = aml->GetSym(hGTASA, "_ZN11CAutomobile13VehicleDamageEftP7CEntityP7CVectorS3_11eWeaponType");

    if (symVehicleDamage)
    {
        aml->Hook((void*)symVehicleDamage, (void*)CAutomobile_VehicleDamage_Hook, (void**)&CAutomobile_VehicleDamage_Orig);
        if (logger) logger->Info("VertexCarDent aktif! Siap mendeformasi RpGeometry.");
    }
}
