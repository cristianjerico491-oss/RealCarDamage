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
    return "net.custom.bulletdent|BulletCarDent|3.0|CustomAuthor";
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
    bool isActive = false;
    int activeFrames = 0;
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
    if (geom->numVertices < 40 || geom->numVertices > 9500 || !geom->morphTarget) return atomic;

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
                if (btVerts[i].distance2(btVerts[j]) < 0.30f)
                    carMesh.softBody->appendLink(i, j);

        btSoftBody::Material* pm = carMesh.softBody->appendMaterial();
        // Kekakuan logam rendah (0.16f) agar melipat permanen seperti kaleng remuk (VehDeform)
        pm->m_kLST = 0.16f; pm->m_kAST = 0.16f;
        carMesh.softBody->m_cfg.kDP = 0.18f;
        carMesh.softBody->m_cfg.piterations = 2;
        carMesh.softBody->setTotalMass(1200.0f, false);
        softWorld->addSoftBody(carMesh.softBody);
    }

    BulletImpulseData* imp = (BulletImpulseData*)data;
    float radSq = imp->radius * imp->radius;

    for (int i = 0; i < carMesh.softBody->m_nodes.size(); i++)
    {
        btSoftBody::Node& node = carMesh.softBody->m_nodes[i];
        btVector3 rest = carMesh.restPositions[i];

        // Jaga ruang duduk pengemudi tengah agar tidak menutupi kamera/CJ, tapi izinkan bingkai kaca depan & moncong remuk
        if (rest.y() > -0.55f && rest.y() < 0.25f && rest.z() > 0.35f) continue;

        float distSq = node.m_x.distance2(imp->localHitPos);
        if (distSq < radSq)
        {
            float factor = 1.0f - (std::sqrt(distSq) / imp->radius);
            factor = factor * factor;

            // Arah lipatan menuju kabin tengah (longitudinal crumple) + sedikit menekuk ke bawah
            btVector3 crumpleTarget(-rest.x() * 0.45f, -rest.y() * 0.85f, -0.22f);
            if (crumpleTarget.length2() > 0.001f) crumpleTarget.normalize();

            btVector3 pushDir = (imp->localImpulse * 0.60f) + (crumpleTarget * 0.40f);
            if (pushDir.length2() > 0.001f) pushDir.normalize();
            if (pushDir.z() > 0.05f) pushDir.setZ(-0.12f);

            btVector3 displacement = pushDir * (imp->power * factor * 0.28f);
            // Maksimal lipatan moncong/bodi hingga 0.62 meter (gaya VehDeform ekstrem)
            if (((node.m_x + displacement) - rest).length() < 0.62f)
            {
                node.m_x += displacement;
                node.m_v += pushDir * (imp->power * factor * 0.65f);
            }
        }
    }

    carMesh.isActive = true;
    carMesh.activeFrames = 25;
    return atomic;
}

// Fungsi membengkokkan roda (camber & pergeseran posisi) di sisi benturan
void DeformNearestWheel(void* automobile, const btVector3& localHitPos, float power)
{
    // Array RwFrame* m_aCarNodes[25] pada CAutomobile (offset +0x648 di GTA SA 2.00 ARM32)
    // Index node roda standar GTA SA: WHEEL_RF=2, WHEEL_RM=3, WHEEL_RB=4, WHEEL_LF=5, WHEEL_LM=6, WHEEL_LB=7
    RwFrame** carNodes = (RwFrame**)((uintptr_t)automobile + 0x648);
    int wheelIndices[4] = { 2, 4, 5, 7 }; // Kanan Depan, Kanan Belakang, Kiri Depan, Kiri Belakang

    for (int idx : wheelIndices)
    {
        RwFrame* wheelFrame = carNodes[idx];
        if (!wheelFrame) continue;

        float dx = wheelFrame->modelling.pos.x - localHitPos.x();
        float dy = wheelFrame->modelling.pos.y - localHitPos.y();
        float dist = std::sqrt(dx * dx + dy * dy);

        // Jika roda berada dalam radius 1.35m dari titik tabrakan
        if (dist < 1.35f)
        {
            float bend = std::min(power * 0.08f, 0.26f) * (1.0f - dist / 1.35f);
            float sideSign = (wheelFrame->modelling.pos.x >= 0.0f) ? 1.0f : -1.0f;

            // Miringkan sudut camber roda (peyang ke dalam/luar) & dorong sedikit ke arah bodi
            wheelFrame->modelling.up.x    += sideSign * bend;
            wheelFrame->modelling.right.z -= sideSign * bend;
            wheelFrame->modelling.pos.x   -= sideSign * (bend * 0.22f);
            wheelFrame->modelling.pos.y   += (localHitPos.y() > 0.0f ? -1.0f : 1.0f) * (bend * 0.25f);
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
    bool isGunshot = (weapon >= 22 && weapon <= 34);
    if (self && vecCoors && damageIntensity > 4.0f && !isGunshot && RpClumpForAllAtomics_Orig)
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

            float power = std::min(damageIntensity * 0.045f, 3.6f);
            imp.power = power;
            imp.radius = 1.30f; // Radius crumple zone luas seperti VehDeform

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

            // Bengkokkan roda & pecahkan kaca depan saat tabrakan keras
            if (damageIntensity > 18.0f)
            {
                DeformNearestWheel(self, imp.localHitPos, power);

                // Pecahkan panel kaca depan (WINDSCREEN = 4, status = 2/3)
                if (CDamageManager_SetPanelStatus_Orig)
                {
                    void* damageMgr = (void*)((uintptr_t)self + 0x5B4);
                    CDamageManager_SetPanelStatus_Orig(damageMgr, 4, 2);
                }
            }

            // Fisika hentakan benturan (rebound & oleng)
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

    float scaledDamage = (!isGunshot && damageIntensity > 4.0f) ? (damageIntensity * 2.2f) : damageIntensity;
    CAutomobile_VehicleDamage_Orig(self, scaledDamage, component, damager, vecCoors, vecDir, weapon);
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
    uintptr_t symGameProcess   = aml->GetSym(hGTASA, "_ZN5CGame7ProcessEv");

    if (symVehicleDamage) aml->Hook((void*)symVehicleDamage, (void*)CAutomobile_VehicleDamage_Hook, (void**)&CAutomobile_VehicleDamage_Orig);
    if (symFix)           aml->Hook((void*)symFix, (void*)CAutomobile_Fix_Hook, (void**)&CAutomobile_Fix_Orig);
    if (symGameProcess)   aml->Hook((void*)symGameProcess, (void*)CGame_Process_Hook, (void**)&CGame_Process_Orig);
}
