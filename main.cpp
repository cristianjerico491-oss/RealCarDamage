#include <mod/aml.h>
#include <mod/logger.h>
#include <btBulletDynamicsCommon.h>
#include <BulletSoftBody/btSoftRigidDynamicsWorld.h>
#include <BulletSoftBody/btSoftBodyHelpers.h>
#include <BulletSoftBody/btSoftBodyRigidBodyCollisionConfiguration.h>
#include <unordered_map>
#include <vector>
#include <cmath>
#include <cstdint>

IAML* aml = nullptr;
ILogger* logger = nullptr;
extern "C" void* GetInterface(const char* name);

extern "C" __attribute__((visibility("default"))) const char* __GetModInfo()
{
    return "net.custom.bulletdent|BulletCarDent|1.0|CustomAuthor";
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

// Komponen Global Bullet Physics SoftBody World
btSoftBodyRigidBodyCollisionConfiguration* collisionConfig = nullptr;
btCollisionDispatcher* dispatcher = nullptr;
btBroadphaseInterface* broadphase = nullptr;
btSequentialImpulseConstraintSolver* solver = nullptr;
btSoftRigidDynamicsWorld* softWorld = nullptr;
btSoftBodyWorldInfo softBodyWorldInfo;

struct BulletCarMesh {
    btSoftBody* softBody = nullptr;
    std::vector<btVector3> restPositions;
    bool isActive = false;
    int activeFrames = 0;
};

std::unordered_map<RpGeometry*, BulletCarMesh> bulletMeshMap;

struct BulletImpulseData {
    btVector3 localHitPos;
    btVector3 localImpulse;
    float radius;
};

void* hGTASA = nullptr;
void* (*RpClumpForAllAtomics_Orig)(void* clump, void* (*callback)(RpAtomic*, void*), void* data) = nullptr;
void* (*RpGeometryLock_Orig)(RpGeometry* geometry, int lockMode) = nullptr;
void* (*RpGeometryUnlock_Orig)(RpGeometry* geometry) = nullptr;

void InitBulletWorld()
{
    if (softWorld) return;
    collisionConfig = new btSoftBodyRigidBodyCollisionConfiguration();
    dispatcher = new btCollisionDispatcher(collisionConfig);
    broadphase = new btDbvtBroadphase();
    solver = new btSequentialImpulseConstraintSolver();
    softWorld = new btSoftRigidDynamicsWorld(dispatcher, broadphase, solver, collisionConfig);
    softWorld->setGravity(btVector3(0, 0, 0)); // Gravitasi ditangani GTA SA, Bullet fokus ke deformasi bodi

    softBodyWorldInfo.m_dispatcher = dispatcher;
    softBodyWorldInfo.m_broadphase = broadphase;
    softBodyWorldInfo.m_gravity.setValue(0, 0, 0);
    softBodyWorldInfo.m_sparsesdf.Initialize();
}

// Membuat atau memberi impuls pada btSoftBody milik mesh mobil
RpAtomic* BulletImpulseCallback(RpAtomic* atomic, void* data)
{
    if (!atomic || !atomic->geometry || !data || !softWorld) return atomic;
    RpGeometry* geom = atomic->geometry;
    if (geom->numVertices < 40 || geom->numVertices > 8000 || !geom->morphTarget) return atomic;

    RwV3d* verts = geom->morphTarget[0].verts;
    if (!verts) return atomic;

    BulletCarMesh& carMesh = bulletMeshMap[geom];
    if (!carMesh.softBody)
    {
        std::vector<btVector3> btVerts(geom->numVertices);
        carMesh.restPositions.resize(geom->numVertices);

        for (int i = 0; i < geom->numVertices; i++)
        {
            btVector3 pos(verts[i].x, verts[i].y, verts[i].z);
            btVerts[i] = pos;
            carMesh.restPositions[i] = pos;
        }

        // Inisialisasi btSoftBody dari titik-titik mesh mobil
        carMesh.softBody = new btSoftBody(&softBodyWorldInfo, geom->numVertices, btVerts.data(), nullptr);

        // Hubungkan titik terdekat sebagai pegas struktural Bullet Physics
        for (int i = 0; i < geom->numVertices; i++)
        {
            for (int j = i + 1; j < geom->numVertices; j++)
            {
                if (btVerts[i].distance2(btVerts[j]) < 0.25f) // Jarak antar node < 0.5m
                {
                    carMesh.softBody->appendLink(i, j);
                }
            }
        }

        btSoftBody::Material* pm = carMesh.softBody->appendMaterial();
        pm->m_kLST = 0.35f; // Kekakuan linear logam
        pm->m_kAST = 0.35f; // Kekakuan sudut
        carMesh.softBody->m_cfg.kDP = 0.08f; // Redaman
        carMesh.softBody->m_cfg.piterations = 2;
        carMesh.softBody->setTotalMass(1200.0f, false);
        softWorld->addSoftBody(carMesh.softBody);
    }

    BulletImpulseData* imp = (BulletImpulseData*)data;
    float radSq = imp->radius * imp->radius;

    // Terapkan gaya dorong Bullet Physics ke node yang terkena tabrakan
    for (int i = 0; i < carMesh.softBody->m_nodes.size(); i++)
    {
        btSoftBody::Node& node = carMesh.softBody->m_nodes[i];
        float distSq = node.m_x.distance2(imp->localHitPos);

        if (distSq < radSq)
        {
            float factor = 1.0f - (std::sqrt(distSq) / imp->radius);
            factor = factor * factor;

            // Geser posisi target dan beri gaya ke solver Bullet
            btVector3 displacement = imp->localImpulse * (factor * 0.18f);
            btVector3 totalOffset = (node.m_x + displacement) - carMesh.restPositions[i];

            // Batasi maksimal kedalaman penyok 0.40 meter agar tidak menembus kabin
            if (totalOffset.length() < 0.40f)
            {
                node.m_x += displacement;
                node.m_v += imp->localImpulse * factor;
            }
        }
    }

    carMesh.isActive = true;
    carMesh.activeFrames = 45; // Jalankan solver Bullet selama 45 frame setelah benturan
    return atomic;
}

// Sinkronisasi hasil kalkulasi btSoftBody Bullet kembali ke mesh GTA SA
void StepBulletPhysics(float dt)
{
    if (!softWorld) return;

    bool anyActive = false;
    for (auto& pair : bulletMeshMap)
    {
        if (pair.second.isActive && pair.second.activeFrames > 0)
        {
            anyActive = true;
            break;
        }
    }
    if (!anyActive) return;

    softWorld->stepSimulation(dt, 1, dt);

    for (auto& pair : bulletMeshMap)
    {
        RpGeometry* geom = pair.first;
        BulletCarMesh& carMesh = pair.second;

        if (!carMesh.isActive || carMesh.activeFrames <= 0 || !carMesh.softBody || !geom->morphTarget) continue;

        RwV3d* verts = geom->morphTarget[0].verts;
        if (verts)
        {
            if (RpGeometryLock_Orig) RpGeometryLock_Orig(geom, 0x01);
            int count = std::min((int)geom->numVertices, (int)carMesh.softBody->m_nodes.size());
            for (int i = 0; i < count; i++)
            {
                const btVector3& pos = carMesh.softBody->m_nodes[i].m_x;
                verts[i].x = pos.x();
                verts[i].y = pos.y();
                verts[i].z = pos.z();
            }
            if (RpGeometryUnlock_Orig) RpGeometryUnlock_Orig(geom);
        }

        carMesh.activeFrames--;
        if (carMesh.activeFrames <= 0) carMesh.isActive = false;
    }
}

void (*CAutomobile_VehicleDamage_Orig)(void* self, float damageIntensity, unsigned short component, void* damager, RwV3d* vecCoors, RwV3d* vecDir, int weapon);
void CAutomobile_VehicleDamage_Hook(void* self, float damageIntensity, unsigned short component, void* damager, RwV3d* vecCoors, RwV3d* vecDir, int weapon)
{
    bool isGunshot = (weapon >= 22 && weapon <= 34);
    if (self && vecCoors && damageIntensity > 6.0f && !isGunshot && RpClumpForAllAtomics_Orig)
    {
        RwMatrix* mat = *(RwMatrix**)((uintptr_t)self + 0x14);
        void* rwClump = *(void**)((uintptr_t)self + 0x18);

        if (mat && rwClump)
        {
            float relX = vecCoors->x - mat->pos.x;
            float relY = vecCoors->y - mat->pos.y;
            float relZ = vecCoors->z - mat->pos.z;

            BulletImpulseData imp;
            imp.localHitPos.setValue(
                relX * mat->right.x + relY * mat->right.y + relZ * mat->right.z,
                relX * mat->up.x    + relY * mat->up.y    + relZ * mat->up.z,
                relX * mat->at.x    + relY * mat->at.y    + relZ * mat->at.z
            );

            float power = damageIntensity * 0.03f;
            if (power > 2.5f) power = 2.5f;

            if (vecDir)
            {
                imp.localImpulse.setValue(
                    (vecDir->x * mat->right.x + vecDir->y * mat->right.y + vecDir->z * mat->right.z) * power,
                    (vecDir->x * mat->up.x    + vecDir->y * mat->up.y    + vecDir->z * mat->up.z) * power,
                    (vecDir->x * mat->at.x    + vecDir->y * mat->at.y    + vecDir->z * mat->at.z) * power
                );
            }
            else
            {
                btVector3 dir = -imp.localHitPos;
                if (dir.length2() > 0.001f) dir.normalize();
                imp.localImpulse = dir * power;
            }

            imp.radius = 0.90f;
            RpClumpForAllAtomics_Orig(rwClump, BulletImpulseCallback, &imp);
        }
    }

    CAutomobile_VehicleDamage_Orig(self, damageIntensity, component, damager, vecCoors, vecDir, weapon);
}

void (*CAutomobile_Fix_Orig)(void* self);
void CAutomobile_Fix_Hook(void* self)
{
    CAutomobile_Fix_Orig(self);
    if (self && RpClumpForAllAtomics_Orig)
    {
        void* rwClump = *(void**)((uintptr_t)self + 0x18);
        if (rwClump)
        {
            RpClumpForAllAtomics_Orig(rwClump, [](RpAtomic* atomic, void*) -> RpAtomic* {
                if (atomic && atomic->geometry)
                {
                    auto it = bulletMeshMap.find(atomic->geometry);
                    if (it != bulletMeshMap.end() && it->second.softBody && atomic->geometry->morphTarget)
