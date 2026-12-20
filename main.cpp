# main.cpp - Plugin Penyok Mobil Progresif GTA SA AML 32-bit

#include <mod/aml.h>#include <mod/logger.h>#include <unordered_map>
// Identitas mod wajib dengan visibility default agar tidak tersembunyi oleh -fvisibility=hiddenextern "C" __attribute__((visibility("default"))) const char* __GetModInfo()
{
    return "net.custom.realdent|RealisticCarDent|1.1|CustomAuthor";
}
void* hGTASA = nullptr;bool bInitialized = false;
// Menyimpan jumlah benturan untuk setiap kendaraan berdasarkan alamat memorinyastd::unordered_map<void*, int> hitCounter;
// Pointer fungsi asli CAutomobile::VehicleDamage (GTA SA Android 2.00 ARM32)void (*CAutomobile_VehicleDamage_Orig)(void* self, float damageIntensity, unsigned short component, void* damager, void* vecCoors, void* vecDir, int weapon);
// Hook fungsi utama tabrakan fisik kendaraanvoid CAutomobile_VehicleDamage_Hook(void* self, float damageIntensity, unsigned short component, void* damager, void* vecCoors, void* vecDir, int weapon)
{
    // Abaikan kerusakan dari tembakan peluru biasa (ID senjata 22-34)
    bool isGunshot = (weapon >= 22 && weapon <= 34);

    // Proses setiap benturan fisik dengan intensitas > 1.5f
    if (damageIntensity > 1.5f && !isGunshot)
    {
        hitCounter[self]++;
        int totalHits = hitCounter[self];

        // Pengali deformasi progresif: tabrakan pertama 2.5x, bertambah 0.5x setiap tabrakan berikutnya (maks 8.0x)
        float dentMultiplier = 2.0f + (totalHits * 0.5f);
        if (dentMultiplier > 8.0f) dentMultiplier = 8.0f;

        float boostedDamage = damageIntensity * dentMultiplier;
        CAutomobile_VehicleDamage_Orig(self, boostedDamage, component, damager, vecCoors, vecDir, weapon);
        return;
    }

    CAutomobile_VehicleDamage_Orig(self, damageIntensity, component, damager, vecCoors, vecDir, weapon);
}
// Pointer fungsi asli CDamageManager::ProgressPanelDamagebool (*CDamageManager_ProgressPanelDamage_Orig)(void* self, unsigned char panel);
// Hook untuk mempercepat tingkat penyok dan terlepasnya panel (bemper, kap mesin, sayap)bool CDamageManager_ProgressPanelDamage_Hook(void* self, unsigned char panel)
{
    // Panggil fungsi asli 2x agar setiap benturan langsung menaikkan level penyok panel secara signifikan
    CDamageManager_ProgressPanelDamage_Orig(self, panel);
    return CDamageManager_ProgressPanelDamage_Orig(self, panel);
}
// Pointer fungsi asli destructor CAutomobile untuk mencegah kebocoran memorivoid (*CAutomobile_Destructor_Orig)(void* self);
void CAutomobile_Destructor_Hook(void* self)
{
    hitCounter.erase(self);
    CAutomobile_Destructor_Orig(self);
}
// Fungsi inisialisasi hook utamavoid InitMod()
{
    if (bInitialized) return;

    // Pastikan interface aml sudah siap sebelum memanggil fungsi AML
    if (!aml) return;

    hGTASA = aml->GetLibHandle("libGTASA.so");
    if (!hGTASA) return;

    bInitialized = true;

    if (logger)
    {
        logger->SetTag("RealisticCarDent");
    }

    // Ambil alamat simbol terverifikasi dari libGTASA.so 32-bit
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
// Dipanggil secara standar oleh loader AML saat memuat plugin dari folder mods/extern "C" __attribute__((visibility("default"))) void OnModLoad()
{
    InitMod();
}
// Cadangan otomatis jika library dimuat langsung via dlopen sebelum OnModLoad dipanggil__attribute__((constructor)) void AutoInit()
{
    InitMod();
}


