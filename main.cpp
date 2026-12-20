#include <mod/aml.h>
#include <mod/logger.h>
#include <unordered_map>
#include <vector>
#include <cmath>
#include <cstdint>

IAML* aml = nullptr;
ILogger* logger = nullptr;
extern "C" void* GetInterface(const char* name);

extern "C" __attribute__((visibility("default"))) const char* __GetModInfo()
{
    return "net.custom.massspring|MassSpringCarPhysics|1.0|CustomAuthor";
}

struct RwV3d {
    float x, y, z;
};

struct RwMatrix {
    RwV3d right;   uint32_t flags;
    RwV3d up;      uint32_t pad1;
    RwV3d at;      uint32_t pad2;
    RwV3d pos;     uint32_t pad3;
};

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

// Struktur simulasi fisika untuk tiap titik poligon (Vertex Node)
struct SpringNode {
    RwV3d restPos;       // Posisi asli sebelum penyok
    RwV3d plasticOffset; // Pergeseran penyok permanen (plastisitas logam)
    RwV3d currentOffset; // Pergeseran saat ini (termasuk getaran pegas)
    RwV3d velocity;      // Kecepatan gerak titik logam
};

struct GeometryPhysicsData {
    bool initialized = false;
    bool isDirty = false;
    std::vector<SpringNode> nodes;
};

// Menyimpan data pegas untuk tiap mesh geometri mobil
std::unordered_map<RpGeometry*, GeometryPhysicsData> geomPhysicsMap;

struct ImpulseEvent {
    RwV3d localHitPos;
    RwV3d localForce;
    float radius;
};

void* hGTASA = nullptr;
void* (*RpClumpForAllAtomics_Orig)(void* clump, void* (*callback)(RpAtomic*, void*), void* data) = nullptr;
void* (*RpGeometryLock_Orig)(RpGeometry* geometry, int lockMode) = nullptr;
void* (*RpGeometryUnlock_Orig)(RpGeometry* geometry) = nullptr;

// Parameter Fisika Pegas Logam Mobil (bisa disesuaikan)
const float SPRING_STIFFNESS = 18.0f;  // Kekakuan pelat logam (semakin besar = semakin cepat membal)
const float SPRING_DAMPING   = 0.82f;  // Redaman getaran (0.0 - 1.0, mencegah getaran tak berhenti)
const float PLASTIC_RATIO    = 0.78f;  // 78% benturan keras menjadi penyok permanen, 22% membal
const float MAX_DENT_DEPTH   = 0.42f;  // Batas maksimal kedalaman penyok (meter)

// Callback untuk memberikan gaya dorong (impulse) pada titik massa di area tabrakan
RpAtomic* ApplyImpulseCallback(RpAtomic* atomic, void* data)
{
    if (!atomic || !atomic->geometry || !data) return atomic;
    RpGeometry* geom = atomic->geometry;
    if (geom->numVertices < 35 || geom->numVertices > 15000 || !geom->morphTarget) return atomic;

    RwV3d* verts = geom->morphTarget[0].verts;
    if (!verts) return atomic;

    GeometryPhysicsData& phys = geomPhysicsMap[geom];
    if (!phys.initialized || (int)phys.nodes.size() != geom->numVertices)
    {
        phys.nodes.resize(geom->numVertices);
        for (int i = 0; i < geom->numVertices; i++)
        {
            phys.nodes[i].restPos = verts[i];
            phys.nodes[i].plasticOffset = {0.0f, 0.0f, 0.0f};
            phys.nodes[i].currentOffset = {0.0f, 0.0f, 0.0f};
            phys.nodes[i].velocity = {0.0f, 0.0f, 0.0f};
        }
        phys.initialized = true;
    }

    ImpulseEvent* ev = (ImpulseEvent*)data;
    float radSq = ev->radius * ev->radius;

    for (int i = 0; i < geom->numVertices; i++)
    {
        RwV3d currentPos = {
            phys.nodes[i].restPos.x + phys.nodes[i].currentOffset.x,
            phys.nodes[i].restPos.y + phys.nodes[i].currentOffset.y,
            phys.nodes[i].restPos.z + phys.nodes[i].currentOffset.z
        };

        float dx = currentPos.x - ev->localHitPos.x;
        float dy = currentPos.y - ev->localHitPos.y;
        float dz = currentPos.z - ev->localHitPos.z;
        float distSq = dx * dx + dy * dy + dz * dz;

        if (distSq < radSq)
        {
            float dist = std::sqrt(distSq);
            float falloff = 1.0f - (dist / ev->radius);
            falloff = falloff * falloff;

            // Tambahkan kecepatan dorong ke titik massa
            phys.nodes[i].velocity.x += ev->localForce.x * falloff;
            phys.nodes[i].velocity.y += ev->localForce.y * falloff;
            phys.nodes[i].velocity.z += ev->localForce.z * falloff;
            phys.isDirty = true;
        }
    }

    return atomic;
}

// Fungsi update simulasi pegas setiap frame game (dt = delta time ~0.025s pada 40 FPS)
void UpdateAllSpringPhysics(float dt)
{
    if (dt <= 0.0f || dt > 0.1f) dt = 0.025f;

    for (auto& pair : geomPhysicsMap)
    {
        RpGeometry* geom = pair.first;
        GeometryPhysicsData& phys = pair.second;

        if (!phys.initialized || !phys.isDirty || !geom || !geom->morphTarget) continue;
        RwV3d* verts = geom->morphTarget[0].verts;
        if (!verts) continue;

        if (RpGeometryLock_Orig) RpGeometryLock_Orig(geom, 0x01);

        bool stillMoving = false;

        for (int i = 0; i < geom->numVertices; i++)
        {
            SpringNode& node = phys.nodes[i];

            // Hitung gaya pegas (Hukum Hooke) menuju titik keseimbangan plastis
            float dispX = node.currentOffset.x - node.plasticOffset.x;
            float dispY = node.currentOffset.y - node.plasticOffset.y;
            float dispZ = node.currentOffset.z - node.plasticOffset.z;

            // Jika pelat logam terdorong melewati batas elastis, geser titik penyok permanen (plasticity)
            float dispMag = std::sqrt(dispX * dispX + dispY * dispY + dispZ * dispZ);
            if (dispMag > 0.025f)
            {
                node.plasticOffset.x += dispX * PLASTIC_RATIO * 0.35f;
                node.plasticOffset.y += dispY * PLASTIC_RATIO * 0.35f;
                node.plasticOffset.z += dispZ * PLASTIC_RATIO * 0.35f;

                // Batasi kedalaman penyok maksimal agar bodi tidak tembus ke dalam kabin
                float plastMag = std::sqrt(
                    node.plasticOffset.x * node.plasticOffset.x +
                    node.plasticOffset.y * node.plasticOffset.y +
                    node.plasticOffset.z * node.plasticOffset.z
                );
                if (plastMag > MAX_DENT_DEPTH)
                {
                    float scale = MAX_DENT_DEPTH / plastMag;
                    node.plasticOffset.x *= scale;
                    node.plasticOffset.y *= scale;
                    node.plasticOffset.z *= scale;
                }
            }

            // Akselerasi pegas: F = -k * x
            float accelX = -SPRING_STIFFNESS * (node.currentOffset.x - node.plasticOffset.x);
            float accelY = -SPRING_STIFFNESS * (node.currentOffset.y - node.plasticOffset.y);
            float accelZ = -SPRING_STIFFNESS * (node.currentOffset.z - node.plasticOffset.z);

            node.velocity.x = (node.velocity.x + accelX * dt) * SPRING_DAMPING;
            node.velocity.y = (node.velocity.y + accelY * dt) * SPRING_DAMPING;
            node.velocity.z = (node.velocity.z + accelZ * dt) * SPRING_DAMPING;

            node.currentOffset.x += node.velocity.x * dt;
            node.currentOffset.y += node.velocity.y * dt;
            node.currentOffset.z += node.velocity.z * dt;

            // Terapkan posisi baru ke mesh RenderWare
            verts[i].x = node.restPos.x + node.currentOffset.x;
            verts[i].y = node.restPos.y + node.currentOffset.y;
            verts[i].z = node.restPos.z + node.currentOffset.z;

            // Cek apakah titik ini masih bergetar
            float speedSq = node.velocity.x * node.velocity.x + node.velocity.y * node.velocity.y + node.velocity.z * node.velocity.z;
            if (speedSq > 0.0001f) stillMoving = true;
        }

        if (RpGeometryUnlock_Orig) RpGeometryUnlock_Orig(geom);
        phys.isDirty = stillMoving;
    }
}

// Hook CAutomobile::VehicleDamage untuk menangkap benturan
void (*CAutomobile_VehicleDamage_Orig)(void* self, float damageIntensity, unsigned short component, void* damager, RwV3d* vecCoors, RwV3d* vecDir, int weapon);
void CAutomobile_VehicleDamage_Hook(void* self, float damageIntensity, unsigned short component, void* damager, RwV3d* vecCoors, RwV3d* vecDir, int weapon)
{
    bool isGunshot = (weapon >= 22 && weapon <= 34);
    if (self && vecCoors && damageIntensity > 5.0f && !isGunshot && RpClumpForAllAtomics_Orig)
    {
        RwMatrix* mat = *(RwMatrix**)((uintptr_t)self + 0x14);
        void* rwClump = *(void**)((uintptr_t)self + 0x18);

        if (mat && rwClump)
        {
            float relX = vecCoors->x - mat->pos.x;
            float relY = vecCoors->y - mat->pos.y;
            float relZ = vecCoors->z - mat->pos.z;

            ImpulseEvent ev;
            ev.localHitPos.x = relX * mat->right.x + relY * mat->right.y + relZ * mat->right.z;
            ev.localHitPos.y = relX * mat->up.x    + relY * mat->up.y    + relZ * mat->up.z;
            ev.localHitPos.z = relX * mat->at.x    + relY * mat->at.y    + relZ * mat->at.z;

            float forceMag = damageIntensity * 0.045f;
            if (forceMag > 6.5f) forceMag = 6.5f;

            if (vecDir)
            {
                ev.localForce.x = (vecDir->x * mat->right.x + vecDir->y * mat->right.y + vecDir->z * mat->right.z) * forceMag;
                ev.localForce.y = (vecDir->x * mat->up.x    + vecDir->y * mat->up.y    + vecDir->z * mat->up.z) * forceMag;
                ev.localForce.z = (vecDir->x * mat->at.x    + vecDir->y * mat->at.y    + vecDir->z * mat->at.z) * forceMag;
            }
            else
            {
                float len = std::sqrt(ev.localHitPos.x * ev.localHitPos.x + ev.localHitPos.y * ev.localHitPos.y + ev.localHitPos.z * ev.localHitPos.z);
                if (len > 0.01f)
