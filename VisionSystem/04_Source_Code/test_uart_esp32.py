"""
===============================================================================
  test_uart_esp32.py — PROGRAM PENGUJIAN KOMUNIKASI SERIAL UART KE ESP32
  Tugas Akhir: Quality Control Kapasitor Berdasarkan Polaritas
  Husein Alhamid (4212301035)
===============================================================================
"""

import sys
import time
import argparse
from pathlib import Path

ROOT_DIR = Path(__file__).parent.parent.resolve()
sys.path.append(str(ROOT_DIR / "04_Source_Code"))

import serial

from utils.uart_handler import KoneksiUART, cari_port_esp32
from utils.uart_protocol import encode_heartbeat_packet, format_ascii_debug

def main():
    parser = argparse.ArgumentParser(description="Test Komunikasi Serial UART ESP32")
    parser.add_argument('--port', type=str, default="AUTO", help='Port COM ESP32 (misal AUTO, COM3, COM4)')
    parser.add_argument('--baudrate', type=int, default=115200, help='Baudrate serial (default: 115200)')
    parser.add_argument('--angle', type=float, default=180.0, help='Sudut koreksi yang ingin diuji (0, 90, 180, -90, dsb.)')
    parser.add_argument('--esp32-ascii', action='store_true', help='Kirim teks legacy ASCII langsung ke bridge ESP32 (PING / K<id>,S<sudut>,R<koreksi>)')
    args = parser.parse_args()

    print("=" * 65)
    print("  PENGUJIAN KOMUNIKASI SERIAL UART ESP32")
    print("=" * 65)

    detected = cari_port_esp32()
    print(f"  Deteksi Otomatis Port : {detected if detected else '(Tidak terdeteksi port aktif)'}")
    print(f"  Port yang Digunakan   : {args.port if args.port != 'AUTO' else (detected or 'COM3')}")
    print(f"  Baudrate              : {args.baudrate} bps")
    print("=" * 65)

    koreksi = args.angle
    cls_id = 1 if abs(koreksi) < 1.0 else 2
    sudut_act = abs(koreksi) % 360.0

    if args.esp32_ascii:
        target_port = args.port if args.port != "AUTO" else (detected or "COM3")
        try:
            ser = serial.Serial(port=target_port, baudrate=args.baudrate, timeout=0.5)
        except serial.SerialException as exc:
            print(f"\n[!] Gagal membuka port ESP32 {target_port}: {exc}")
            return
        try:
            time.sleep(1.5)
            print("\n[1] Mengirim sinyal uji 'PING' ke ESP32 (legacy ASCII)...")
            ser.write(b"PING\n")
            time.sleep(0.5)
            ack = ser.readline().decode("utf-8", errors="ignore").strip()
            print(f"    [ESP32 Respon]: {ack}" if ack else "    (Belum ada respon teks dari ESP32)")

            paket = f"K{cls_id},S{sudut_act:.1f},R{koreksi:.1f}\n"
            print(f"\n[2] Mengirim paket legacy ASCII: {paket.strip()}")
            ser.write(paket.encode("ascii"))
            t_start = time.time()
            dapat_ack = False
            while time.time() - t_start < 2.5:
                ack = ser.readline().decode("utf-8", errors="ignore").strip()
                if ack:
                    print(f"    [ESP32 ACK] -> {ack}")
                    dapat_ack = True
                    break
                time.sleep(0.1)
            if dapat_ack:
                print("\n[OK] SUKSES! ESP32 menerima paket legacy ASCII.")
            else:
                print("\n[i] Data telah dikirim. Pastikan firmware ESP32 mendukung format 'K<id>,S<sudut>,R<koreksi>'.")
        finally:
            ser.close()
        return

    uart = KoneksiUART(port=args.port, baudrate=args.baudrate)

    if not uart.is_connected:
        print("\n[!] PERINGATAN: Perangkat UART belum terhubung ke komputer.")
        print("    1. Pastikan kabel USB sudah dicolokkan ke port USB PC.")
        print("    2. Periksa driver USB-UART / Virtual COM di Device Manager.")
        print("    3. Gunakan --port COMx jika lebih dari satu port aktif.\n")
        return

    print("\n[1] Mengirim heartbeat biner 18-byte (0x02)...")
    hb_ok = uart.kirim(encode_heartbeat_packet(seq=1), force=True)
    print(f"    Heartbeat queued: {hb_ok}")
    time.sleep(0.5)

    dbg = format_ascii_debug(1, cls_id, 0.0, 0.0, sudut_act, koreksi)
    print(f"\n[2] Mengirim paket deteksi biner 18-byte (0x01): {dbg.strip()}")
    det_ok = uart.kirim_deteksi(
        obj_id=1,
        class_id=cls_id,
        x_mm=0.0,
        y_mm=0.0,
        angle_deg=sudut_act,
        servo_correction_deg=koreksi,
        force=True,
    )
    time.sleep(0.5)
    health = uart.diagnostic_health
    print(f"    Detection queued: {det_ok}")
    print(f"    Transport health: ready={health.get('ready')} fault={health.get('fault')} "
          f"admission_failures={health.get('admission_failures')} decoder_errors={health.get('decoder_errors')}")
    if det_ok:
        print("\n[OK] Paket biner 18-byte diterima antrean TX.")
    else:
        print("\n[i] Paket tidak masuk antrean TX (STM32 belum READY atau terjadi admission failure).")

    uart.tutup()

if __name__ == "__main__":
    main()
