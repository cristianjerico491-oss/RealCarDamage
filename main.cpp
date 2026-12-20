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
    return "net.custom.bulletdent|BulletCarDent|3.1|CustomAuthor";
}

struct RwV3d { float x, y, z; };
struct RwMatrix {
    RwV3d right;   uint32_t flags;
    RwV3d forward; uint32_t pad1;
    RwV3d up;      uint32_t pad2;
    RwV3d pos;     uint32_t pad3;
};

struct RwFrame {
    uint8_t object[8];
    void* parent;
    RwMatrix modelling;
    RwMatrix ltm;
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
    bool needsUpdate = false;
};

std::unordered_map<RpGeometry*, BulletCarMesh> bulletMeshMap;
struct BulletImpulseData { btVector3 localHitPos, localImpulse; float radius, power; };

void* hGTASA = nullptr;
void* (*RpClumpForAllAtomics_Orig)(void* clump, RpAtomic* (*callback)(RpAtomic*, void*), void* data) = nullptr;
void* (*RpGeometryLock_Orig)(RpGeometry* geometry, int lockMode) = nullptr;
void* (*RpGeometryUnlock_Orig)(RpGeometry* geometry) = nullptr;
void (*CDamageManager_SetPanelStatus_Orig)(void* damageMgr, int panel, unsigned int status) = nullptr;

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
    // Turunkan batas minimal vertex jadi 12 agar bemper dan kap mesin juga ikut terdeformasi!
    if (geom->numVertices < 12 || geom->numVertices > 12000 || !geom->morphTarget) return atomic;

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
        softWorld->addSoftBody(carMesh.softBody);
    }

    BulletImpulseData* imp = (BulletImpulseData*)data;
    float radSq = imp->radius * imp->radius;

    if (RpGeometryLock_Orig) RpGeometryLock_Orig(geom, 0x01);

    for (int i = 0; i < geom->numVertices; i++)
    {
        btSoftBody::Node& node = carMesh.softBody->m_nodes[i];
        btVector3 rest = carMesh.restPositions[i];

        // Lindungi area kursi pengemudi (tengah)
        if (rest.y() > -0.50f && rest.y() < 0.25f && rest.z() > 0.30f) continue;

        // Gunakan jarak mendatar 2D (X dan Y) agar titik kontak bemper bawah tetap menarik kap mesin & pilar atas!
        float dx = node.m_x.x() - imp->localHitPos.x();
        float dy = node.m_x.y() - imp->localHitPos.y();
        float distSq2D = dx * dx + dy * dy;

        if (distSq2D < radSq)
        {
            float factor = 1.0f - (std::sqrt(distSq2D) / imp->radius);
            factor = factor * factor;

            // Dorong bodi masuk menuju pusat mobil (crumple ke belakang/dalam)
            btVector3 crumpleDir(-rest.x() * 0.55f, -rest.y() * 0.90f, -0.18f);
            if (crumpleDir.length2() > 0.001f) crumpleDir.normalize();

            btVector3 pushDir = (imp->localImpulse * 0.50f) + (crumpleDir * 0.50f);
            if (pushDir.length2() > 0.001f) pushDir.normalize();
            if (pushDir.z() > 0.05f) pushDir.setZ(-0.10f);

            btVector3 displacement = pushDir * (imp->power * factor * 0.34f);
            btVector3 newPos = node.m_x + displacement;

            // Batas lipatan maksimal 0.72 meter agar moncong mobil benar-benar melipat seperti VehDeform
            if ((newPos - rest).length() < 0.72f)
            {
                node.m_x = newPos;
                verts[i].x = newPos.x();
                verts[i].y = newPos.y();
                verts[i].z = newPos.z();
            }
        }
    }

    if (RpGeometryUnlock_Orig) RpGeometryUnlock_Orig(geom);
    return atomic;
}

void DeformNearestWheel(void* automobile, const btVector3& localHitPos, float power)
{
    RwFrame** carNodes = (RwFrame**)((uintptr_t)automobile + 0x648);
    int wheelIndices[4] = { 2, 4, 5, 7 };

    for (int idx : wheelIndices)
    {
        RwFrame* wheelFrame = carNodes[idx];
        if (!wheelFrame) continue;

        float dx = wheelFrame->modelling.pos.x - localHitPos.x();
        float dy = wheelFrame->modelling.pos.y - localHitPos.y();
        float dist = std::sqrt(dx * dx + dy * dy);

        if (dist < 1.45f)
        {
            float bend = std::min(power * 0.11f, 0.32f) * (1.0f - dist / 1.45f);
            float sideSign = (wheelFrame->modelling.pos.x >= 0.0f) ? 1.0f : -1.0f;

            wheelFrame->modelling.up.x    += sideSign * bend;
            wheelFrame->modelling.right.z -= sideSign * bend;
            wheelFrame->modelling.pos.x   -= sideSign * (bend * 0.28f);
            wheelFrame->modelling.pos.y   += (localHitPos.y() > 0.0f ? -1.0f : 1.0f) * (bend * 0.32f);
        }
    }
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
                    verts[i].x = it->second.restPositions[i].x();
                    verts[i].y = it->second.restPositions[i].y();
                    verts[i].z = it->second.restPositions[i].z();
                }
                if (RpGeometryUnlock_Orig) RpGeometryUnlock_Orig(atomic->geometry);
            }
        }
    }
    return atomic;
}

void (*CAutomobile_VehicleDamage_Orig)(void* self, float damageIntensity, unsigned short component, void* damager, RwV3d* vecCoors, RwV3d* vecDir, int weapon);
void CAutomobile_VehicleDamage_Hook(void* self, float damageIntensity, unsigned short component, void* damager, RwV3d* vecCoors, RwV3d* vecDir, int weapon)
{
    bool isGunshot = (weapon >= 22 && weapon <= 34);
    if (self && vecCoors && damageIntensity > 3.5f && !isGunshot && RpClumpForAllAtomics_Orig)
    {
        RwMatrix* mat = *(RwMatrix**)((uintptr_t)self + 0x14);
        void* rwClump = *(void**)((uintptr_t)self + 0x18);
        if (mat && rwClump)
        {
            float rx = vecCoors->x - mat->pos.x, ry = vecCoors->y - mat->pos.y, rz = vecCoors->z - mat->pos.z;
            BulletImpulseData imp;
            imp.localHitPos.setValue(rx * mat->right.x   + ry * mat->right.y   + rz * mat->right.z,
                                     rx * mat->forward.x + ry * mat->forward.y + rz * mat->forward.z,
                                     rx * mat->up.x      + ry * mat->up.y      + rz * mat->up.z);

            float power = std::min(damageIntensity * 0.055f, 4.2f);
            imp.power = power;
            imp.radius = 1.40f;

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

            if (damageIntensity > 14.0f)
            {
                DeformNearestWheel(self, imp.localHitPos, power);
                if (CDamageManager_SetPanelStatus_Orig)
                {
                    void* damageMgr = (void*)((uintptr_t)self + 0x5B4);
                    CDamageManager_SetPanelStatus_Orig(damageMgr, 4, 2);
                }
            }

            if (damageIntensity > 12.0f && vecDir)
            {
                RwV3d* moveSpeed = (RwV3d*)((uintptr_t)self + 0x44);
                RwV3d* turnSpeed = (RwV3d*)((uintptr_t)self + 0x50);
                float bounceFactor = std::min(damageIntensity * 0.0020f, 0.16f);
                moveSpeed->x += vecDir->x * bounceFactor;
                moveSpeed->y += vecDir->y * bounceFactor;
                moveSpeed->z += std::abs(vecDir->z) * bounceFactor * 0.35f + 0.015f;
                turnSpeed->z += (imp.localHitPos.x() * imp.localImpulse.y() - imp.localHitPos.y() * imp.localImpulse.x()) * bounceFactor * 0.30f;
            }
        }
    }

    float adjustedDamage = (!isGunshot && damageIntensity > 4.0f) ? (damageIntensity * 0.70f) : damageIntensity;
    CAutomobile_VehicleDamage_Orig(self, adjustedDamage, component, damager, vecCoors, vecDir, weapon);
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

extern "C" __attribute__((visibility("default"))) void OnModLoad()
{
    aml = (IAML*)GetInterface("AMLInterface");
    if (!aml) return;
    hGTASA = aml->GetLibHandle("libGTASA.so");
    if (!hGTASA) return;

    InitBulletWorld();
    RpClumpForAllAtomics_Orig          = (void* (*)(void*, RpAtomic* (*)(RpAtomic*, void*), void*))aml->GetSym(hGTASA, "_Z20RpClumpForAllAtomicsP7RpClumpPFP8RpAtomicS2_PvES3_");
    RpGeometryLock_Orig                = (void* (*)(RpGeometry*, int))aml->GetSym(hGTASA, "_Z14RpGeometryLockP10RpGeometryi");
    RpGeometryUnlock_Orig              = (void* (*)(RpGeometry*))aml->GetSym(hGTASA, "_Z16RpGeometryUnlockP10RpGeometry");
    CDamageManager_SetPanelStatus_Orig = (void (*)(void*, int, unsigned int))aml->GetSym(hGTASA, "_ZN14CDamageManager14SetPanelStatusEij");

    uintptr_t symVehicleDamage = aml->GetSym(hGTASA, "_ZN11CAutomobile13VehicleDamageEftP7CEntityP7CVectorS3_11eWeaponType");
    uintptr_t symFix           = aml->GetSym(hGTASA, "_ZN11CAutomobile3FixEv");

    if (symVehicleDamage) aml->Hook((void*)symVehicleDamage, (void*)CAutomobile_VehicleDamage_Hook, (void**)&CAutomobile_VehicleDamage_Orig);
    if (symFix)           aml->Hook((void*)symFix, (void*)CAutomobile_Fix_Hook, (void**)&CAutomobile_Fix_Orig);
}
