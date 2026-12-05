# Lab 2.1 DC Motor: โค้ด MATLAB และไฟล์ MotorXplorer

โฟลเดอร์นี้รวมไฟล์ Simulink ที่ใช้ทดลองและเก็บค่า, firmware และสคริปต์ MATLAB ที่ใช้สร้างกราฟในรายงาน
ไฟล์ทั้งหมดเป็นสำเนาจากโฟลเดอร์ `DCmotor` (ตัวจริงยังอยู่ที่เดิม)

## วิธีใช้

สคริปต์ส่วนใหญ่หาข้อมูลจากโฟลเดอร์เดียวกับตัวสคริปต์ (`fileparts(mfilename('fullpath'))`)
จะรันได้ต้องมีโฟลเดอร์ข้อมูลวางอยู่ข้างกัน ตามโครงสร้างนี้:

```
<โฟลเดอร์งาน>/
  *.slx, *.m, motorxplorer.bin       (ไฟล์ในโฟลเดอร์นี้)
  CalibrateCurrent/                  (สคริปต์ calibrate + calibratecurrent*.mat)
  noload_20261120_010618/            (No-load Sign-Magnitude)
  NoLoad_Neg/noload_20261120_131306/ และ noload_20261120_143920/  (No-load Locked Anti-Phase)
  stall/                             (stall*.mat + Stall-torque-DCmotor.xlsx)
  PWMlowpass/                        (ทดสอบ PWM 2 kHz 3 ครั้ง)
```

ข้อมูลดิบอยู่ในไฟล์ zip ที่ส่งไปก่อนหน้า (`RawData_export/`) แตกไฟล์ไว้ในโฟลเดอร์เดียวกับไฟล์ชุดนี้ได้เลย

## 1) ไฟล์ที่ใช้ทดลองและเก็บค่า

| ไฟล์ | ใช้ทำอะไร |
|---|---|
| `motorxplorer.bin` | Firmware ของ NUCLEO-G474RE |
| `MotorXploer.slx` | โมเดลหลัก: รับความเร็ว/กระแส/Load Cell ผ่าน Waijung Host Serial (1 kHz), แปลง ADC → A, Velocity/Current LPF, NoLoad Sequencer (Auto Mode = 1) ใช้ทดลอง No-load Sign-Magnitude |
| `MotorXploer_NoLoadNeg.slx` | เหมือน MotorXploer.slx แต่ Sequencer สั่ง Duty 0 → −100 % ใช้ทดลอง Locked Anti-Phase |
| `MotorXploer_Manual.slx` | ตั้ง Duty และความถี่ PWM ด้วยมือ ใช้ทดลอง Stall |

ตั้ง port ของ Host Serial เป็น `<auto>` หรือ COM ของบอร์ดก่อนรัน

## 2) สคริปต์สร้างและแก้โมเดล

| ไฟล์ | หน้าที่ |
|---|---|
| `build_noload_model.m` | ใส่ NoLoad Sequencer, Auto Mode, Switch และ StopFcn ลงใน MotorXploer.slx |
| `build_noload_neg_model.m` | สร้าง MotorXploer_NoLoadNeg.slx (Duty 0 → −100 %) |
| `build_manual_model.m` | สร้าง MotorXploer_Manual.slx |
| `build_pwm_lpf_test.m` | ใส่ PWM LPF Test sequencer (ทดสอบ 2 kHz 3 ครั้ง) |
| `add_current_block.m` | บล็อก "ADC to Current" (I = 0.031405·ADC − 66.0045) |
| `add_current_lpf.m`, `add_velocity_lpf.m`, `use_filterdesigner_blocks.m`, `lpf_design.m` | Current LPF และ Velocity LPF (Butterworth อันดับ 2, fc = 20 Hz) |

## 3) สคริปต์รันการทดลองและบันทึกผลอัตโนมัติ

| ไฟล์ | หน้าที่ |
|---|---|
| `run_noload_auto.m` | รัน No-load Sign-Magnitude ครบชุด (7 รอบ × 5 ความถี่ × 11 Duty) |
| `run_noload_neg.m` | รัน No-load Locked Anti-Phase (`run_noload_neg('quick')` = เช็คสั้น 17 s) |
| `run_pwm_velocity_test.m` | รันทดสอบ PWM 2 kHz 3 ครั้ง |
| `noload_autosave.m`, `pwm_lpf_autosave.m` | เรียกจาก StopFcn ของโมเดล บันทึก raw_out.mat และสรุปผลเมื่อซิมจบ |
| `analyze_noload.m` | สรุปทุกจุดเป็น summary_all.csv |
| `analyze_pwm_lpf.m` | แยกข้อมูลทดสอบ PWM 2 kHz เป็นไฟล์ละ Duty ละครั้ง (PWMlowpass/run_*) |
| `run_noload_experiment.m`, `run_noload_lap.m` | ตัวรันรุ่นแรก ไม่ได้ใช้กับผลในรายงาน (เก็บไว้อ้างอิง) |

## 4) สคริปต์วิเคราะห์และสร้างกราฟในรายงาน

| ไฟล์ | กราฟ / ผลลัพธ์ | ข้อมูลที่ใช้ |
|---|---|---|
| `CalibrateCurrent/calibrate_current.m` | กราฟ calibrate WCS1700, calibration_points.csv | CalibrateCurrent/*.mat |
| `CalibrateCurrent/recheck_current.m` | ตรวจซ้ำสมการ calibrate | CalibrateCurrent/*-test.mat |
| `CalibrateCurrent/fft_lowpass_current.m` | FFT ของกระแส, Bode และผล LPF fc 5–50 Hz | CalibrateCurrent/*.mat |
| `noload_report_analysis.m` | ความเร็ว/กระแสกับ Duty, FFT, Bode, ผล LPF, การทำซ้ำ, กราฟ calibrate (fig1–fig7) | noload_20261120_010618 |
| `analyze_velocity_noise.m`, `plot_fft_cutoff.m` | noise ความเร็ว, FFT และเลือก fc ของ Velocity LPF | PWMlowpass/run_* |
| `analyze_noload_neg.m` | กราฟ Locked Anti-Phase และเทียบกับ SM | NoLoad_Neg/noload_* |
| `motor_characteristic.m` | K_m, R, K_b, B และ Characteristic Curve ทุกความถี่, กราฟสรุปแบบ datasheet (โฟลเดอร์ characteristic/) | noload_20261120_010618, stall/ |
| `make_report_char.m` | กราฟ Speed / Current / Power / Efficiency กับ Torque แยกหัวข้อ (C1–C4) | characteristic/characteristic_points.csv |
| `make_report_figures.m` | รูปคลื่นกระแส (แบบจำลอง RL), SM เทียบ LAP, การสูญเสียและประสิทธิภาพ, H-Bridge (R1–R5) | noload_20261120_010618, NoLoad_Neg, characteristic/ |

ลำดับรันสำหรับกราฟ Characteristic: `motor_characteristic` → `make_report_char` → `make_report_figures`

ค่าที่ตั้งไว้ใน `motor_characteristic.m`: ก้านยาว r = 112.5 mm, V_dd = 12 V (ยังไม่ได้วัดด้วยมิเตอร์)
