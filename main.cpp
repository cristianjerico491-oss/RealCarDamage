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
extern "C" __attribute__((visibility("default"))) const char* __GetModInfo()
{
    return "net.custom.bulletdent|BulletCarDent|4.1|CustomAuthor";
}

struct RwV3d { float x, y, z; };
struct RwMatrix {
    RwV3d right;   uint32_t flags;
    RwV3d forward; uint32_t pad1;
    RwV3d up;      uint32_t pad2;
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
    uint8_t objectType, flags;
    uint16_t lockedSinceLastInst;
    int32_t refCount, numTriangles, numVertices, numMorphTargets, numTexCoordSets;
    void* triangles; void* preLitLum; void* texCoords[8]; void* mesh; void* resEntry;
    RpMorphTarget* morphTarget;
};

btSoftBodyRigidBodyCollisionConfiguration* collisionConfig = nullptr;
btCollisionDispatcher* dispatcher = nullptr;
btBroadphaseInterface* broadphase = nullptr;
btSequentialImpulseConstraintSolver* solver = nullptr;
btSoftRigidDynamicsWorld* softWorld = nullptr;
btSoftBodyWorldInfo softBodyWorldInfo;

struct BulletCarMesh {
    btSoftBody* softBody = nullptr;
    std::vector<btVector3> restPositions;
};

std::unordered_map<RpGeometry*, BulletCarMesh> bulletMeshMap;
struct BulletImpulseData { btVector3 localHitPos, localImpulse; float radius, power; };

void* hGTASA = nullptr;
void* (*RpClumpForAllAtomics_Orig)(void* clump, void* (*callback)(void*, void*), void* data) = nullptr;
void* (*RpGeometryLock_Orig)(RpGeometry* geometry, int lockMode) = nullptr;
void* (*RpGeometryUnlock_Orig)(RpGeometry* geometry) = nullptr;
bool (*RwResourcesFreeResEntry_Orig)(void* entry) = nullptr;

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

// Ambil RpGeometry* yang valid dari RpAtomic (cek offset +0x28, +0x2C, +0x30, +0x34)
RpGeometry* GetAtomicGeometry(void* atomic)
{
    if (!atomic) return nullptr;
    int offsets[] = { 0x28, 0x2C, 0x30, 0x34 };
    for (int off : offsets)
    {
        RpGeometry* geom = *(RpGeometry**)((uintptr_t)atomic + off);
        if (geom && (uintptr_t)geom > 0x10000000)
        {
            // Di RenderWare, objectType untuk RpGeometry selalu 1 atau 0x01, dengan numVertices > 0 dan numTriangles > 0
            if (geom->numVertices >= 12 && geom->numVertices <= 25000 &&
                geom->numTriangles >= 4 && geom->numTriangles <= 30000 &&
                geom->numMorphTargets >= 1 && geom->numMorphTargets <= 16 &&
                geom->morphTarget && (uintptr_t)geom->morphTarget > 0x10000000)
            {
                return geom;
            }
        }
    }
    return nullptr;
}

void* GetVehicleClump(void* vehicle)
{
    int offsets[] = { 0x18, 0x1C, 0x20 };
    for (int off : offsets)
    {
        void* ptr = *(void**)((uintptr_t)vehicle + off);
        if (ptr && (uintptr_t)ptr > 0x10000000 && *(uint8_t*)ptr == 2) return ptr;
    }
    return nullptr;
}

RwMatrix* GetVehicleMatrix(void* vehicle)
{
    int offsets[] = { 0x14, 0x18, 0x10 };
    for (int off : offsets)
    {
        RwMatrix* mat = *(RwMatrix**)((uintptr_t)vehicle + off);
        if (mat && (uintptr_t)mat > 0x10000000)
        {
            float lenSq = mat->right.x * mat->right.x + mat->right.y * mat->right.y + mat->right.z * mat->right.z;
            if (lenSq > 0.85f && lenSq < 1.15f) return mat;
        }
    }
    return nullptr;
}
void* BulletImpulseCallback(void* atomic, void* data)
{
    RpGeometry* geom = GetAtomicGeometry(atomic);
    if (!geom || !data || !softWorld) return atomic;

    RwV3d* verts = geom->morphTarget[0].verts;
    if (!verts || (uintptr_t)verts < 0x10000000) return atomic;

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
        softWorld->addSoftBody(carMesh.softBody);
    }

    BulletImpulseData* imp = (BulletImpulseData*)data;
    float radSq = imp->radius * imp->radius;

    if (RpGeometryLock_Orig) RpGeometryLock_Orig(geom, 0x01);

    bool modified = false;
    for (int i = 0; i < geom->numVertices; i++)
    {
        btSoftBody::Node& node = carMesh.softBody->m_nodes[i];
        btVector3 rest = carMesh.restPositions[i];

        if (rest.y() > -0.50f && rest.y() < 0.25f && rest.z() > 0.30f) continue;

        float dx = node.m_x.x() - imp->localHitPos.x();
        float dy = node.m_x.y() - imp->localHitPos.y();
        float distSq2D = dx * dx + dy * dy;

        if (distSq2D < radSq)
        {
            float factor = 1.0f - (std::sqrt(distSq2D) / imp->radius);
            factor = factor * factor;

            btVector3 crumpleDir(-rest.x() * 0.55f, -rest.y() * 0.90f, -0.18f);
            if (crumpleDir.length2() > 0.001f) crumpleDir.normalize();

            btVector3 pushDir = (imp->localImpulse * 0.50f) + (crumpleDir * 0.50f);
            if (pushDir.length2() > 0.001f) pushDir.normalize();
            if (pushDir.z() > 0.05f) pushDir.setZ(-0.10f);

            btVector3 displacement = pushDir * (imp->power * factor * 0.38f);
            btVector3 newPos = node.m_x + displacement;

            if ((newPos - rest).length() < 0.78f)
            {
                node.m_x = newPos;
                verts[i].x = newPos.x();
                verts[i].y = newPos.y();
                verts[i].z = newPos.z();
                modified = true;
            }
        }
    }

    if (modified)
    {
        geom->lockedSinceLastInst = 0xFFFF;
        if (geom->resEntry && RwResourcesFreeResEntry_Orig)
        {
            RwResourcesFreeResEntry_Orig(geom->resEntry);
            geom->resEntry = nullptr;
        }
    }

    if (RpGeometryUnlock_Orig) RpGeometryUnlock_Orig(geom);
    return atomic;
}

void* ResetAtomicCallback(void* atomic, void*)
{
    RpGeometry* geom = GetAtomicGeometry(atomic);
    if (geom)
    {
        auto it = bulletMeshMap.find(geom);
        if (it != bulletMeshMap.end() && it->second.softBody)
        {
            RwV3d* verts = geom->morphTarget[0].verts;
            if (verts)
            {
                if (RpGeometryLock_Orig) RpGeometryLock_Orig(geom, 0x01);
                int count = std::min((int)geom->numVertices, (int)it->second.softBody->m_nodes.size());
                for (int i = 0; i < count; i++)
                {
                    it->second.softBody->m_nodes[i].m_x = it->second.restPositions[i];
                    verts[i].x = it->second.restPositions[i].x();
                    verts[i].y = it->second.restPositions[i].y();
                    verts[i].z = it->second.restPositions[i].z();
                }
                geom->lockedSinceLastInst = 0xFFFF;
                if (geom->resEntry && RwResourcesFreeResEntry_Orig)
                {
                    RwResourcesFreeResEntry_Orig(geom->resEntry);
                    geom->resEntry = nullptr;
                }
                if (RpGeometryUnlock_Orig) RpGeometryUnlock_Orig(geom);
            }
        }
    }
    return atomic;
}

void (*CAutomobile_VehicleDamage_Orig)(void* self, float damageIntensity, unsigned short component, void* damager, RwV3d* vecCoors, RwV3d* vecDir, int weapon);
void CAutomobile_VehicleDamage_Hook(void* self, float damageIntensity, unsigned short component, void* damager, RwV3d* vecCoors, RwV3d* vecDir, int weapon)
{
    bool isGunshot = (weapon >= 22 && weapon <= 34);
    if (self && vecCoors && damageIntensity > 3.0f && !isGunshot && RpClumpForAllAtomics_Orig)
    {
        RwMatrix* mat = GetVehicleMatrix(self);
        void* rwClump = GetVehicleClump(self);

        if (mat && rwClump)
        {
            float rx = vecCoors->x - mat->pos.x, ry = vecCoors->y - mat->pos.y, rz = vecCoors->z - mat->pos.z;
            BulletImpulseData imp;
            imp.localHitPos.setValue(rx * mat->right.x   + ry * mat->right.y   + rz * mat->right.z,
                                     rx * mat->forward.x + ry * mat->forward.y + rz * mat->forward.z,
                                     rx * mat->up.x      + ry * mat->up.y      + rz * mat->up.z);

            float power = std::min(damageIntensity * 0.065f, 4.5f);
            imp.power = power;
            imp.radius = 1.45f;

            if (vecDir)
                imp.localImpulse.setValue(vecDir->x * mat->right.x   + vecDir->y * mat->right.y   + vecDir->z * mat->right.z,
                                          vecDir->x * mat->forward.x + vecDir->y * mat->forward.y + vecDir->z * mat->forward.z,
                                          vecDir->x * mat->up.x      + vecDir->y * mat->up.y      + vecDir->z * mat->up.z);
            else {
                btVector3 dir = -imp.localHitPos;
                if (dir.length2() > 0.001f) dir.normalize();
                imp.localImpulse = dir;
            }

            RpClumpForAllAtomics_Orig(rwClump, BulletImpulseCallback, &imp);
        }
    }

    float safeDamage = (!isGunshot && damageIntensity > 4.0f) ? (damageIntensity * 0.40f) : damageIntensity;
    CAutomobile_VehicleDamage_Orig(self, safeDamage, component, damager, vecCoors, vecDir, weapon);
}

void (*CAutomobile_Fix_Orig)(void* self);
void CAutomobile_Fix_Hook(void* self)
{
    CAutomobile_Fix_Orig(self);
    if (self && RpClumpForAllAtomics_Orig)
    {
        void* rwClump = GetVehicleClump(self);
        if (rwClump) RpClumpForAllAtomics_Orig(rwClump, ResetAtomicCallback, nullptr);
    }
}

extern "C" __attribute__((visibility("default"))) void OnModLoad()
{
    aml = (IAML*)GetInterface("AMLInterface");
    if (!aml) return;
    hGTASA = aml->GetLibHandle("libGTASA.so");
    if (!hGTASA) return;

    InitBulletWorld();
    RpClumpForAllAtomics_Orig    = (void* (*)(void*, void* (*)(void*, void*), void*))aml->GetSym(hGTASA, "_Z20RpClumpForAllAtomicsP7RpClumpPFP8RpAtomicS2_PvES3_");
    RpGeometryLock_Orig          = (void* (*)(RpGeometry*, int))aml->GetSym(hGTASA, "_Z14RpGeometryLockP10RpGeometryi");
    RpGeometryUnlock_Orig        = (void* (*)(RpGeometry*))aml->GetSym(hGTASA, "_Z16RpGeometryUnlockP10RpGeometry");
    RwResourcesFreeResEntry_Orig = (bool (*)(void*))aml->GetSym(hGTASA, "_Z23RwResourcesFreeResEntryP10RwResEntry");

    uintptr_t symVehicleDamage = aml->GetSym(hGTASA, "_ZN11CAutomobile13VehicleDamageEftP7CEntityP7CVectorS3_11eWeaponType");
    uintptr_t symFix           = aml->GetSym(hGTASA, "_ZN11CAutomobile3FixEv");

    if (symVehicleDamage) aml->Hook((void*)symVehicleDamage, (void*)CAutomobile_VehicleDamage_Hook, (void**)&CAutomobile_VehicleDamage_Orig);
    if (symFix)           aml->Hook((void*)symFix, (void*)CAutomobile_Fix_Hook, (void**)&CAutomobile_Fix_Orig);
}
