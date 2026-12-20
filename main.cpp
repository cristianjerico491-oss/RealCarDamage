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

struct RwV3d { float x, y, z; };
struct RwMatrix {
    RwV3d right; uint32_t flags;
    RwV3d up;    uint32_t pad1;
    RwV3d at;    uint32_t pad2;
    RwV3d pos;   uint32_t pad3;
};

struct RpMorphTarget {
    void* parentGeom;
    RwV3d boundingSphereCenter;
    float boundingSphereRadius;
    RwV3d* verts;
    RwV3d* normals;
};

struct RpGeometry {
    uint8_t objectType, flags;
    uint16_t lockedSinceLastInst;
    int32_t refCount, numTriangles, numVertices, numMorphTargets, numTexCoordSets;
    void* triangles; void* preLitLum; void* texCoords[8]; void* mesh; void* resEntry;
    RpMorphTarget* morphTarget;
};

struct RpAtomic { uint8_t pad[0x34]; RpGeometry* geometry; };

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
struct BulletImpulseData { btVector3 localHitPos, localImpulse; float radius; };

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
    softWorld->setGravity(btVector3(0, 0, 0));
    softBodyWorldInfo.m_dispatcher = dispatcher;
    softBodyWorldInfo.m_broadphase = broadphase;
    softBodyWorldInfo.m_gravity.setValue(0, 0, 0);
    softBodyWorldInfo.m_sparsesdf.Initialize();
}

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
        carMesh.softBody = new btSoftBody(&softBodyWorldInfo, geom->numVertices, btVerts.data(), nullptr);
        for (int i = 0; i < geom->numVertices; i++)
            for (int j = i + 1; j < geom->numVertices; j++)
                if (btVerts[i].distance2(btVerts[j]) < 0.25f)
                    carMesh.softBody->appendLink(i, j);

        btSoftBody::Material* pm = carMesh.softBody->appendMaterial();
        pm->m_kLST = 0.35f; pm->m_kAST = 0.35f;
        carMesh.softBody->m_cfg.kDP = 0.08f;
        carMesh.softBody->m_cfg.piterations = 2;
        carMesh.softBody->setTotalMass(1200.0f, false);
        softWorld->addSoftBody(carMesh.softBody);
    }

    BulletImpulseData* imp = (BulletImpulseData*)data;
    float radSq = imp->radius * imp->radius;
    for (int i = 0; i < carMesh.softBody->m_nodes.size(); i++)
    {
        btSoftBody::Node& node = carMesh.softBody->m_nodes[i];
        float distSq = node.m_x.distance2(imp->localHitPos);
        if (distSq < radSq)
        {
            float factor = 1.0f - (std::sqrt(distSq) / imp->radius);
            factor = factor * factor;
            btVector3 displacement = imp->localImpulse * (factor * 0.18f);
            if (((node.m_x + displacement) - carMesh.restPositions[i]).length() < 0.40f)
            {
                node.m_x += displacement;
                node.m_v += imp->localImpulse * factor;
            }
        }
    }
    carMesh.isActive = true;
    carMesh.activeFrames = 45;
    return atomic;
}

RpAtomic* ResetAtomicCallback(RpAtomic* atomic, void*)
{
    if (atomic && atomic->geometry)
    {
        auto it = bulletMeshMap.find(atomic->geometry);
        if (it != bulletMeshMap.end() && it->second.softBody && atomic->geometry->morphTarget)
        {
            RwV3d* verts = atomic->geometry->morphTarget[0].verts;
            if (verts)
            {
                if (RpGeometryLock_Orig) RpGeometryLock_Orig(atomic->geometry, 0x01);
                int count = std::min((int)atomic->geometry->numVertices, (int)it->second.softBody->m_nodes.size());
                for (int i = 0; i < count; i++)
                {
                    it->second.softBody->m_nodes[i].m_x = it->second.restPositions[i];
                    it->second.softBody->m_nodes[i].m_v.setZero();
                    verts[i].x = it->second.restPositions[i].x();
                    verts[i].y = it->second.restPositions[i].y();
                    verts[i].z = it->second.restPositions[i].z();
                }
                if (RpGeometryUnlock_Orig) RpGeometryUnlock_Orig(atomic->geometry);
                it->second.isActive = false;
            }
        }
    }
    return atomic;
}

void StepBulletPhysics(float dt)
{
    if (!softWorld) return;
    bool anyActive = false;
    for (auto& pair : bulletMeshMap)
        if (pair.second.isActive && pair.second.activeFrames > 0) { anyActive = true; break; }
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
                verts[i].x = pos.x(); verts[i].y = pos.y(); verts[i].z = pos.z();
            }
            if (RpGeometryUnlock_Orig) RpGeometryUnlock_Orig(geom);
        }
        if (--carMesh.activeFrames <= 0) carMesh.isActive = false;
    }
}

void (*CAutomobile_VehicleDamage_Orig)(void* self, float damageIntensity, unsigned short component, void* damager, RwV3d* vecCoors, RwV3d* vecDir, int weapon);
void CAutomobile_VehicleDamage_Hook(void* self, float damageIntensity, unsigned short component, void* damager, RwV3d* vecCoors, RwV3d* vecDir, int weapon)
{
    if (self && vecCoors && damageIntensity > 6.0f && !(weapon >= 22 && weapon <= 34) && RpClumpForAllAtomics_Orig)
    {
        RwMatrix* mat = *(RwMatrix**)((uintptr_t)self + 0x14);
        void* rwClump = *(void**)((uintptr_t)self + 0x18);
        if (mat && rwClump)
        {
            float rx = vecCoors->x - mat->pos.x, ry = vecCoors->y - mat->pos.y, rz = vecCoors->z - mat->pos.z;
            BulletImpulseData imp;
            imp.localHitPos.setValue(rx * mat->right.x + ry * mat->right.y + rz * mat->right.z,
                                     rx * mat->up.x    + ry * mat->up.y    + rz * mat->up.z,
                                     rx * mat->at.x    + ry * mat->at.y    + rz * mat->at.z);
            float power = std::min(damageIntensity * 0.03f, 2.5f);
            if (vecDir)
                imp.localImpulse.setValue((vecDir->x * mat->right.x + vecDir->y * mat->right.y + vecDir->z * mat->right.z) * power,
                                          (vecDir->x * mat->up.x    + vecDir->y * mat->up.y    + vecDir->z * mat->up.z) * power,
                                          (vecDir->x * mat->at.x    + vecDir->y * mat->at.y    + vecDir->z * mat->at.z) * power);
            else {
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
        if (rwClump) RpClumpForAllAtomics_Orig(rwClump, ResetAtomicCallback, nullptr);
    }
}

void (*CGame_Process_Orig)();
void CGame_Process_Hook()
{
    CGame_Process_Orig();
    StepBulletPhysics(0.025f);
}

extern "C" __attribute__((visibility("default"))) void OnModLoad()
{
    aml = (IAML*)GetInterface("AMLInterface");
    logger = (ILogger*)GetInterface("LogInterface");
    if (!aml) return;
    if (logger) logger->SetTag("BulletCarDent");
        hGTASA = aml->GetLibHandle("libGTASA.so");
    if (!hGTASA) return;

    InitBulletWorld();
    RpClumpForAllAtomics_Orig = (void* (*)(void*, void* (*)(RpAtomic*, void*), void*))aml->GetSym(hGTASA, "_Z20RpClumpForAllAtomicsP7RpClumpPFP8RpAtomicS2_PvES3_");
    RpGeometryLock_Orig       = (void* (*)(RpGeometry*, int))aml->GetSym(hGTASA, "_Z14RpGeometryLockP10RpGeometryi");
    RpGeometryUnlock_Orig     = (void* (*)(RpGeometry*))aml->GetSym(hGTASA, "_Z16RpGeometryUnlockP10RpGeometry");

    uintptr_t symVehicleDamage = aml->GetSym(hGTASA, "_ZN11CAutomobile13VehicleDamageEftP7CEntityP7CVectorS3_11eWeaponType");
    uintptr_t symFix           = aml->GetSym(hGTASA, "_ZN11CAutomobile3FixEv");
    uintptr_t symGameProcess   = aml->GetSym(hGTASA, "_ZN5CGame7ProcessEv");

    if (symVehicleDamage) aml->Hook((void*)symVehicleDamage, (void*)CAutomobile_VehicleDamage_Hook, (void**)&CAutomobile_VehicleDamage_Orig);
    if (symFix)           aml->Hook((void*)symFix, (void*)CAutomobile_Fix_Hook, (void**)&CAutomobile_Fix_Orig);
    if (symGameProcess)   aml->Hook((void*)symGameProcess, (void*)CGame_Process_Hook, (void**)&CGame_Process_Orig);
}


