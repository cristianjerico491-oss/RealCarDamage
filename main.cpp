#include <mod/aml.h>
#include <mod/logger.h>
#include <unordered_map>

extern "C" __attribute__((visibility("default"))) const char* __GetModInfo()
{
    return "net.custom.realdent|RealisticCarDent|1.1|CustomAuthor";
}

void* hGTASA = nullptr;
bool bInitialized = false;
std::unordered_map<void*, int> hitCounter;

void (*CAutomobile_VehicleDamage_Orig)(void* self, float damageIntensity, unsigned short component, void* damager, void* vecCoors, void* vecDir, int weapon);

void CAutomobile_VehicleDamage_Hook(void* self, float damageIntensity, unsigned short component, void* damager, void* vecCoors, void* vecDir, int weapon)
{
    bool isGunshot = (weapon >= 22 && weapon <= 34);
    if (damageIntensity > 1.5f && !isGunshot)
    {
        hitCounter[self]++;
        int totalHits = hitCounter[self];

        float dentMultiplier = 2.0f + (totalHits * 0.5f);
        if (dentMultiplier > 8.0f) dentMultiplier = 8.0f;

        float boostedDamage = damageIntensity * dentMultiplier;
        CAutomobile_VehicleDamage_Orig(self, boostedDamage, component, damager, vecCoors, vecDir, weapon);
        return;
    }

    CAutomobile_VehicleDamage_Orig(self, damageIntensity, component, damager, vecCoors, vecDir, weapon);
}

bool (*CDamageManager_ProgressPanelDamage_Orig)(void* self, unsigned char panel);

bool CDamageManager_ProgressPanelDamage_Hook(void* self, unsigned char panel)
{
    CDamageManager_ProgressPanelDamage_Orig(self, panel);
    return CDamageManager_ProgressPanelDamage_Orig(self, panel);
}

void (*CAutomobile_Destructor_Orig)(void* self);

void CAutomobile_Destructor_Hook(void* self)
{
    hitCounter.erase(self);
    CAutomobile_Destructor_Orig(self);
}

void InitMod()
{
    if (bInitialized) return;
    if (!aml) return;

    hGTASA = aml->GetLibHandle("libGTASA.so");
    if (!hGTASA) return;

    bInitialized = true;

    if (logger)
    {
        logger->SetTag("RealisticCarDent");
    }

    uintptr_t symVehicleDamage = aml->GetSym(hGTASA, "_ZN11CAutomobile13VehicleDamageEftP7CEntityP7CVectorS3_11eWeaponType");
    uintptr_t symPanelDamage   = aml->GetSym(hGTASA, "_ZN14CDamageManager19ProgressPanelDamageEh");
    uintptr_t symDestructor    = aml->GetSym(hGTASA, "_ZN11CAutomobileD2Ev");

    if (symVehicleDamage)
    {
        aml->Hook((void*)symVehicleDamage, (void*)CAutomobile_VehicleDamage_Hook, (void**)&CAutomobile_VehicleDamage_Orig);
        if (logger) logger->Info("Hook CAutomobile::VehicleDamage berhasil terpasang!");
    }

    if (symPanelDamage)
    {
        aml->Hook((void*)symPanelDamage, (void*)CDamageManager_ProgressPanelDamage_Hook, (void**)&CDamageManager_ProgressPanelDamage_Orig);
        if (logger) logger->Info("Hook CDamageManager::ProgressPanelDamage berhasil terpasang!");
    }

    if (symDestructor)
    {
        aml->Hook((void*)symDestructor, (void*)CAutomobile_Destructor_Hook, (void**)&CAutomobile_Destructor_Orig);
    }
}

extern "C" __attribute__((visibility("default"))) void OnModLoad()
{
    InitMod();
}

__attribute__((constructor)) void AutoInit()
{
    InitMod();
}
