#include <mod/aml.h>
#include <mod/logger.h>
#include <unordered_map>

// Wajib pakai visibility("default") karena build.yml memakai -fvisibility=hidden
extern "C" __attribute__((visibility("default"))) const char* __GetModInfo()
{
    return "net.custom.realdent|RealisticCarDent|1.0|CustomAuthor";
}

void* hGTASA = nullptr;
std::unordered_map<void*, int> hitCounter;

void (*CAutomobile_VehicleDamage_Orig)(void* self, float damageIntensity, unsigned short component, void* damager, void* vecCoors, void* vecDir, int weapon);

void CAutomobile_VehicleDamage_Hook(void* self, float damageIntensity, unsigned short component, void* damager, void* vecCoors, void* vecDir, int weapon)
{
    // Filter benturan fisik (abaikan senjata api ID 22-34) dengan intensitas > 3.0f
    bool isGunshot = (weapon >= 22 && weapon <= 34);
    if (damageIntensity > 3.0f && !isGunshot)
    {
        hitCounter[self]++;
        int totalHits = hitCounter[self];

        // Pengali penyok progresif: tabrakan ke-1 = 2.0x, bertambah 0.45x tiap nabrak lagi (maks 5.5x)
        float dentMultiplier = 1.55f + (totalHits * 0.45f);
        if (dentMultiplier > 5.5f) dentMultiplier = 5.5f;

        float boostedDamage = damageIntensity * dentMultiplier;
        CAutomobile_VehicleDamage_Orig(self, boostedDamage, component, damager, vecCoors, vecDir, weapon);
        return;
    }

    CAutomobile_VehicleDamage_Orig(self, damageIntensity, component, damager, vecCoors, vecDir, weapon);
}

void (*CAutomobile_Destructor_Orig)(void* self);
void CAutomobile_Destructor_Hook(void* self)
{
    hitCounter.erase(self);
    CAutomobile_Destructor_Orig(self);
}

extern "C" __attribute__((visibility("default"))) void OnModLoad()
{
    logger->SetTag("RealisticCarDent");
    hGTASA = aml->GetLibHandle("libGTASA.so");

    if (!hGTASA)
    {
        logger->Error("libGTASA.so tidak ditemukan!");
        return;
    }

    uintptr_t symVehicleDamage = aml->GetSym(hGTASA, "_ZN11CAutomobile13VehicleDamageEftP7CEntityP7CVectorS3_11eWeaponType");
    uintptr_t symDestructor    = aml->GetSym(hGTASA, "_ZN11CAutomobileD2Ev");

    if (symVehicleDamage)
    {
        aml->Hook((void*)symVehicleDamage, (void*)CAutomobile_VehicleDamage_Hook, (void**)&CAutomobile_VehicleDamage_Orig);
        logger->Info("Hook CAutomobile::VehicleDamage berhasil terpasang!");
    }
    else
    {
        logger->Error("Gagal menemukan simbol CAutomobile::VehicleDamage!");
    }

    if (symDestructor)
    {
        aml->Hook((void*)symDestructor, (void*)CAutomobile_Destructor_Hook, (void**)&CAutomobile_Destructor_Orig);
    }
}
