#pragma once
// engeldenKC.hpp — Engel kaçış manevrası başlık dosyası
// main.cpp bu fonksiyonu thread'de çağırır, gecikme olmaz

#include <string>
#include <atomic>

// Kaçış durumu — main.cpp bu flag'i okur
extern std::atomic<bool> kacis_devam_ediyor;

// Serial port aç — main.cpp GPS için kullanır
int serial_ac(const std::string& port, int baud);

// Ana kaçış fonksiyonu
// motor_sock : TCP soketi
// hedef_yon  : main.py'den gelen pusula değeri (derece)
// yon        : "sol" veya "sag"
void engelden_kac(
    int                motor_sock,
    double             hedef_yon,
    const std::string& yon
);