#include <mod/aml.h>
#include <mod/logger.h>
#include <unordered_map>

// Pengganti resmi makro MYMOD agar langsung terbaca oleh loader AML tanpa header tambahan
extern "C" const char* __GetModInfo()
{
    return "net.custom.realdent|RealisticCarDent|1.0|CustomAuthor";
}

void* hGTASA = nullptr;

// Menyimpan riwayat berapa kali tiap mobil mengalami benturan
std::unordered_map<void*, int> hitCounter;

// Pointer fungsi asli CAutomobile::VehicleDamage (terverifikasi dari libGTASA.so ARM32)
void (*CAutomobile_VehicleDamage_Orig)(void* self, float damageIntensity, unsigned short component, void* damager, void* vecCoors, void* vecDir, int weapon);

// Fungsi Hook yang menggantikan CAutomobile::VehicleDamage
void CAutomobile_VehicleDamage_Hook(void* self, float damageIntensity, unsigned short component, void* damager, void* vecCoors, void* vecDir, int weapon)
{
    // Filter benturan fisik (bukan tembakan peluru biasa) dengan kekuatan benturan > 6.0f
    if (damageIntensity > 6.0f && (weapon == 54 || weapon == -1 || weapon == 0))
    {
        // Tambah hitungan jumlah tabrakan untuk mobil ini
        hitCounter[self]++;
        int totalHits = hitCounter[self];

        // Pengali penyok progresif:
        // Tabrakan ke-1 = 1.8x, ke-2 = 2.15x, ke-3 = 2.5x, dst. (maksimal 4.5x lipat)
        float dentMultiplier = 1.45f + (totalHits * 0.35f);
        if (dentMultiplier > 4.5f) dentMultiplier = 4.5f;

        // Terapkan intensitas penyok yang sudah diperbesar ke fungsi asli game
        float boostedDamage = damageIntensity * dentMultiplier;
        CAutomobile_VehicleDamage_Orig(self, boostedDamage, component, damager, vecCoors, vecDir, weapon);
        return;
    }

    // Jika bukan benturan fisik keras, teruskan secara normal
    CAutomobile_VehicleDamage_Orig(self, damageIntensity, component, damager, vecCoors, vecDir, weapon);
}

// Hapus mobil dari catatan memori saat hancur/despawn agar tidak terjadi memory leak
void (*CAutomobile_Destructor_Orig)(void* self);
void CAutomobile_Destructor_Hook(void* self)
{
    hitCounter.erase(self);
    CAutomobile_Destructor_Orig(self);
}

extern "C" void OnModLoad()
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
