# LAB 2.2 Stepper Motor — Process Plan Review & Simulink Automation

## 1. ตรวจ Process Plan เทียบกับ manual_lab2 (Lab 2.2 + ตารางที่ 8 Criteria)

### 1.1 Criteria coverage

| Criteria (คะแนน) | อยู่ใน Process Plan แล้ว? | ข้อเสนอแนะ |
|---|---|---|
| หลักการทำงาน/ประเภท Stepper (1.0) | ไม่มีส่วนทฤษฎี | เพิ่มหัวข้อ "ทฤษฎีที่เกี่ยวข้อง": PM / VR / Hybrid, Step angle, Steps/rev, Holding & Detent torque |
| Drive mode: **Wave Drive**, Full, Half, Microstep (1.0) | มี Full/Half/Micro แต่ **ไม่มี Wave Drive** | DRV8825 ทำ Wave Drive ไม่ได้ (Full step ของ DRV8825 = 2 เฟสพร้อมกัน, กระแสเฟสละ 71%) → ระบุชัดว่า Wave Drive อธิบายเชิงทฤษฎีเท่านั้น ตรงกับคำว่า "ในแต่ละโหมด**ที่สามารถทำได้**" ใน criteria |
| แสดงการทำงานจริงแต่ละโหมด + ความต่างของการเคลื่อนที่ (1.0) | Exp A ครบ 6 โหมด | ใช้กราฟ A4 (Time–Position) และ ripple ของความเร็ว (w_act_std) ในแต่ละโหมด |
| ความสัมพันธ์ ความถี่–ความเร็ว แต่ละโหมด (1.0) | Exp A | ใช้ f เท่ากันทุกโหมด (100–500 Hz) จะได้ ω ต่างกัน μ เท่า → ตอบข้อนี้ได้ดี |
| อธิบายสาเหตุที่ความเร็วเปลี่ยนตามความถี่ (1.0) | อยู่ในบทสรุป | ใส่สมการ ω = 2πf / (N_fs·μ) และเทียบกับเส้นทฤษฎี (กราฟ A1, A5) |
| Loss Step + เงื่อนไขที่ทำให้เกิด (1.5) | Exp A + B | ⚠ ดูข้อ 1.2 (ช่วงความถี่ของ Exp A อาจไม่ทำให้เกิด loss step เลย) |
| ข้อดี-ข้อเสียแต่ละ Drive Mode (1.0) | บทสรุป | ต้องมีข้อมูลเปรียบเทียบที่ **ความเร็วเท่ากัน** ด้วย (ข้อ 1.2) |
| ผล Acceleration & Loss Step (1.0) | Exp B | ✔ |
| การทำซ้ำ & ความสมเหตุสมผล (0.5) | ทำซ้ำ 3 ครั้ง + mean | เพิ่ม std / error bar (สคริปต์ทำให้แล้ว) |
| จุดประสงค์, **สมมติฐาน**, ตัวแปร, เอกสารอ้างอิง (1.0) | มีจุดประสงค์ + ตัวแปร | ❗ **ยังไม่มี "สมมติฐาน"** ของ Exp A และ Exp B — ต้องเพิ่ม (ตัวอย่างข้อ 1.3) |
| ขั้นตอนการดำเนินงาน (0.5) | ✔ | |
| ผล/สรุป/อภิปราย (1.0) | มีโครง | |
| ข้อเสนอแนะ & อ้างอิง (0.5) | ไม่มี | เพิ่ม datasheet DRV8825, AMT103-V, motor |
| อธิบายโปรแกรม/วงจรควบคุมแต่ละ Mode (0.5) | ไม่มี | อธิบาย M0–M2, STEP (TIM20_CH3), DIR, EN + โมเดล Simulink ส่วน Automation (ภาคผนวก) |

### 1.2 จุดที่ไม่ตรงกับอุปกรณ์จริง/ควรแก้

1. **บอร์ดไม่ได้ส่ง "Encoder Position" และ "STEP Pulse count" มาให้**
   Host Serial Rx ของ MotorXploer.slx ส่งมาแค่ `Motor Angular Velocity (rad/s)`, `Load Cell (PA0)`, `Current (PA1)`, `PWM Range (echo)`, `Stepper Frequency (echo)`
   → Actual Position ต้องได้จาก **∫ω dt** และ Command Position ต้องได้จาก **∫f_echo dt × step angle** (ทำไว้ในบล็อก Data Processing แล้ว) ควรแก้คำในแผนส่วน Data Acquisition ให้ตรง
2. **Phase A – Phase B Current (Visualization)** วัดไม่ได้ด้วยบอร์ดนี้ เพราะมี current sensor ตัวเดียว (WCS1700 ที่ PA1, ใช้กับ DC motor) และสุ่มแค่ 1 kHz
   ทางเลือก: (ก) ตัดออก หรือ (ข) ร้อยสายเฟส A ผ่าน WCS1700 ทีละเฟส ที่ความถี่ STEP ต่ำ (≤ 50 Hz full step) — ค่า Current (PA1) ถูก log ไว้ในคอลัมน์ `current` อยู่แล้ว หรือ (ค) ใช้ oscilloscope
3. **Homing Sequence**: encoder เป็น incremental ไม่มี index/limit switch → "Homing" ที่ทำได้คือ เปิด driver (EN=0) ที่ f=0 ให้ rotor ล็อกเข้า step แล้ว reset ตำแหน่งเป็น 0 (ระบบ automation ทำแบบนี้ 1 s ก่อนทุกการทดลอง)
4. **Exp A ใช้ f = 100–500 Hz เท่ากันทุกโหมด**: ที่ 1/32 จะได้แค่ 0.9–4.7 RPM ส่วน Full step 30–150 RPM → ไม่น่าจะเกิด loss step ในโหมดใดเลย และเปรียบเทียบ Position Error ข้ามโหมดไม่ยุติธรรม (ความเร็วต่างกัน 32 เท่า)
   แนะนำทำ 2 ชุด: **A-1 ความถี่เท่ากัน** (ตามแผน, ตอบเรื่อง f→ω) และ **A-2 ความเร็วเท่ากัน** (`cfg.expA.scaleByMicrostep = true` → f = f₀·μ) เพื่อเปรียบ error / ripple / loss step ระหว่างโหมด และขยายช่วงความถี่ให้ถึงจุดที่เริ่ม loss step (หาได้จาก pilot run)
5. **Exp B: การหยุดทันทีจาก f_max ทำให้ loss step เอง** (ทดสอบแล้วใน emulator: หยุดจาก 2000 Hz → หาย 163 full steps ทั้งที่ช่วงเร่งไม่หายเลย) → ระบบจึง **ลดความเร็วด้วยอัตราเดียวกัน** (trapezoidal profile) และแยก `lossSteps_run` (ก่อนหยุด = ผลของความเร่ง) กับ `lossSteps` (รวมหลังหยุด) ควรเพิ่ม Deceleration rate เป็น Controlled Variable ในแผน
6. Exp B ควรระบุ Drive Mode ที่ใช้ (ค่าเริ่มต้น = Full step) และ Direction of Rotation เป็น Controlled Variable เหมือน Exp A
7. ส่วน "Torque เมื่อใช้ Drive Mode แต่ละแบบ" ในแผนยังไม่มีการทดลองรองรับ — ถ้าจะเก็บ ให้ใช้ Load Cell + ก้านวัดแรงบิด (หมุนช้า ๆ ดันก้านเข้า load cell จนหลุด step → F_max × r = holding/pull-out torque) ไม่เช่นนั้นให้ตัดออก

### 1.3 ตัวอย่างสมมติฐาน (เพิ่มลงแผน)

- **H-A1**: ω = 2πf / (N_fs·μ) → ω แปรผันตรงกับ f และแปรผกผันกับ μ; ทุกโหมดจะอยู่บนเส้นเดียวกันเมื่อพล็อตเทียบ f/μ
- **H-A2**: ที่ความเร็วเท่ากัน microstep ที่ละเอียดกว่าให้ position error/speed ripple ต่ำกว่า แต่ torque ต่อ microstep (incremental torque) ลดลง
- **H-B1**: อัตราเร่งสูงขึ้น → torque ที่ต้องใช้ (J·α) สูงขึ้น → ความถี่ที่เริ่ม loss step ลดลง และจำนวน loss step เพิ่มขึ้น
- **H-B2**: loss step เกิดเป็นจำนวนเท่าของ 4 full steps (7.2° = 1 pole pitch ของมอเตอร์ 1.8°) เพราะ rotor ตกไปยังจุดสมดุลถัดไป

---

## 2. MotorXploer.slx (ไฟล์ตั้งต้น)

- Solver Fixed-step discrete, Ts = 0.001 s, StopTime = inf
- **Input (Host Serial Rx, binary single ×5)**: Motor Angular Velocity [rad/s], Load Cell (ADC ดิบ), Current (ADC ดิบ), PWM Range (echo), Stepper Frequency (echo)
- **Output (Host Serial Tx)**: PWM Range, Motor Frequency (single) | **Stepper Frequency** (single, sat. 0…inf) | **M0, M1, M2, DIR, EN** (int16)
- Stepper ทั้งหมดสั่งด้วย Constant block ต้องแก้มือทีละค่า → ไม่มีการคำนวณ/บันทึกข้อมูลใด ๆ
- EN Constant ไม่ได้ตั้งค่า (= 1 → driver disabled) ตาม manual

## 3. Data Processing ที่เพิ่ม (บล็อก "Stepper Data Processing")

| ปริมาณ | สูตร | หน่วย | แสดงที่ |
|---|---|---|---|
| Step angle ต่อ pulse | α = 2π / (N_fs·μ) | rad | — |
| Command speed | ω_cmd = s·f_echo·α | rad/s, RPM | Scope Speed |
| Command position | θ_cmd = Σ ω_cmd·Ts (reset ตอน homing) | deg | Scope Position |
| Actual position | θ_act = Σ encSign·ω_meas·Ts | deg | Scope Position |
| Actual speed | ω_act = LPF(ω_meas), f_c = 10 Hz | rad/s, RPM | Scope Speed |
| Position error | e = θ_cmd − ω_cmd·τ − θ_act (τ = หน่วงของการวัดความเร็ว จาก calibration) | deg | Scope Error |
| Loss step (สะสม) | e / (360°/N_fs) | full steps | Scope Error |
| Command accel | α_cmd = s·a_f·α | rad/s² | Scope Accel |
| Actual accel | LPF(dω_act/dt) | rad/s² | Scope Accel |
| Loss flag / f at loss | \|loss\| ≥ 2 full steps → latch f_cmd ครั้งแรก | –, Hz | Display |

**ทำไม threshold = 2 full steps**: load angle สูงสุดก่อนหลุด = 90° ไฟฟ้า = 1 full step; ถ้าตามหลังเกิน 2 full steps (180° ไฟฟ้า) rotor จะไปตกที่จุดสมดุลถัดไปแน่นอน และ error < 2 full steps หลังหยุด = static error/quantization ของ pulse ไม่ใช่ loss step

**ทำไมต้องชดเชย τ**: ความเร็วจากบอร์ดคำนวณจากผลต่าง count ในหน้าต่างเวลา → ช้ากว่าความจริง ~ครึ่งหน้าต่าง ทำให้ θ_act ตามหลัง ω·τ (ที่ 63 rad/s, τ=5 ms → 18° = 10 full steps!) ถ้าไม่ชดเชยจะแจ้ง loss step ผิด; หลังมอเตอร์หยุด error นี้หายไปเอง จึงใช้ **error หลังหยุด** เป็นค่า Loss Step หลัก

ค่าระดับรอบการทดลอง (`stepper_process_run.m`): ω_act mean/std, speed error %, err_ss mean/rms, err_max, err_final, lossSteps, lossSteps_run, lossSteps_stop, f_at_loss, accel_act (linear fit ของ ω ช่วงเร่ง), noise ตอน homing, paceRatio (เวลาจริง/เวลาจำลอง)

---

## 4. ระบบ Automation

```
Automation/
  stepper_lab_config.m        <- แก้ค่าทั้งหมดที่นี่ (โหมด, ความถี่, ความเร่ง, เวลา, ทำซ้ำ)
  build_MotorXploer_Auto.m    <- สร้าง MotorXploer_Auto.slx (บอร์ดจริง) / _Emu.slx (ไม่มีบอร์ด)
  run_stepper_experiments.m   <- รัน Cal -> Exp A -> Exp B อัตโนมัติ + บันทึก + วิเคราะห์
  stepper_run_single.m / stepper_make_params.m / stepper_process_run.m / stepper_analyze_results.m
  mlfb/                       <- โค้ดของ MATLAB Function blocks (Generator, Processing, Emulator)
```

ลำดับต่อ 1 การทดลอง (Stepper Command Generator):
`Homing (EN=0, f=0, reset) 1 s → Run (f คงที่ หรือ ramp) → Decel → Hold (f=0, วัด static error) 1 s → Disable (EN=1)`
โหมด M0–M2 ถูกตั้งจากโปรแกรม จึงเปลี่ยน Drive Mode ได้เองโดยไม่ต้องจับบอร์ด

### วิธีใช้แบบกดปุ่มเดียว (ใน Simulink)

เปิด `Automation/MotorXploer_Auto.slx` (path ถูกเพิ่มให้อัตโนมัติตอนเปิดโมเดล) แล้วเลือกปุ่มบนโมเดล:

| ปุ่ม / การกด | ทำอะไร | ผลลัพธ์ |
|---|---|---|
| **PILOT RUN (Quick)** | Cal 2 ค่า + Exp A (Full, Half, 1/16 × 3 ความถี่) + Exp B 3 ค่า, ทำซ้ำ 2 ครั้ง | ใช้ปรับ fMax / accelHz ก่อนรันจริง |
| **RUN ALL EXPERIMENTS** | Cal → Exp A (6 โหมด × 5 ความถี่ × 3) → Exp B (5 ค่า × 3) ต่อเนื่องจนจบ (~20–25 นาที) | ทุกเคสเข้า Workspace + Excel |
| ปุ่ม **Run** ปกติของ Simulink | รัน 1 เคสตาม `P` ใน Model Workspace (default Full 200 Hz) | เคสนั้นเข้า Workspace + `Data/manual/*.xlsx` |

หลังจบ **แต่ละเคส** ระบบจะ:
- ใส่ Data Series เข้า Workspace: `StepperData.<เคส>` (table ทุกเคส) และ `stepperLast` (เคสล่าสุด); จบทั้งชุดได้ `StepperSummary`
- บันทึก Excel 1 ไฟล์ต่อเคส: sheet `Data` (ทุก sample 1 ms, ชื่อคอลัมน์มีหน่วย), `Metrics`, `Parameters` + ไฟล์ .mat
- จบชุด: `summary.xlsx` (sheet `AllRuns`, `ExpA_mean_std`, `ExpB_mean_std`) + `Figures/*.png`

**ต้องทำเองก่อนกดปุ่ม**: แฟลช motorxplorer.bin, 5V_SEL = E5V + Adapter 24V, ตั้ง Vref (current limit) DRV8825, ต่อ **M0/M1/M2 เข้า PB15/PB14/PB13** (ห้ามต่อค้างกับ 3V3/GND ไม่งั้นเปลี่ยนโหมดอัตโนมัติไม่ได้), STEP→PC8, DIR→PB2, EN→PB1, Encoder A→PA7, B→PA6, สายเฟส A/B มอเตอร์, USB; ระหว่างรันห้ามเปลี่ยนภาระทางกล

### วิธีใช้ (บอร์ดจริง, จาก Command Window)

1. ต่อสาย + ตั้ง Current limit (Vref) ของ DRV8825 + จดค่า Supply Voltage/Current Limit
2. ใน MATLAB:
   ```matlab
   cd('D:\Matlab Plotting Graph\Lab2.2 Stepper Motor\Automation')
   addpath(pwd, fullfile(pwd,'mlfb'))
   build_MotorXploer_Auto('hardware')        % ครั้งแรกครั้งเดียว
   run_stepper_experiments('Quick', true)    % pilot run สั้น ๆ ก่อน
   run_stepper_experiments                   % ชุดเต็ม Cal + A + B, ทำซ้ำ 3 ครั้ง
   ```
3. ผลอยู่ที่ `Automation/Data/<วันเวลา>_hardware/` : .mat + .xlsx ทุกรอบ, `summary.xlsx`, `summary.csv`, `summaryA.csv`, `summaryB.csv`, `Figures/*.png`
4. เปิด `MotorXploer_Auto.slx` แล้วกด Run ตรง ๆ ได้ด้วย (ค่า default = Full step 200 Hz) — ดู Scope 4 ตัว หรือ Data Inspector

### สิ่งที่ต้องตรวจตอนรันบนบอร์ดจริง

- **paceRatio ≈ 1.0** (เปิด real-time pacing ไว้แล้ว) ถ้าห่างจาก 1 มาก แปลว่าเวลา Simulink ไม่ตรงเวลาจริง → ค่าตำแหน่งจาก ∫ จะผิดสเกล
- **Calibration**: speed scale ควร ≈ 1.00 (ถ้า ≈ 0.5/2 → N_fs หรือการต่อ M0–M2 ผิด), encSign ถูกตั้งอัตโนมัติ, τ จาก linear fit
- Exp A/Cal ที่ไม่มี loss step ควรได้ `err_final` < 1 full step (ตรวจ drift ของการ integrate)
- ปรับ `cfg.expB.fMax` และ `cfg.expB.accelHz` จาก pilot run ให้ครอบช่วงที่ "ไม่หาย → เริ่มหาย"
- ตอนติดตั้ง Waijung บนเครื่องนี้มี warning `amg_usbconverter_n_connect_autoport.mexw64 ... module could not be found` (auto COM port) ถ้าบอร์ดเชื่อมต่อไม่ได้ ให้ตั้ง COM port เองใน Host Serial Setup/Rx/Tx

## 5. การทดสอบที่ทำแล้ว (Emulator, ไม่มีบอร์ด)

`run_stepper_experiments('Target','emulator','Quick',true)` — 26 รอบ รันจบ + สร้างกราฟครบ
- ω_act ตรงกับทฤษฎีทุกโหมด (เช่น Full 500 Hz: 15.708/15.708 rad/s, 1/16 100 Hz: 0.197/0.196)
- calibration ได้ encSign = +1, τ = 4.5 ms (ค่าจริงของ emulator 5 ms)
- Exp B: 4000 Hz/s ไม่หาย, 16000 Hz/s หายที่ 2000 Hz, 32000 Hz/s หายที่ 1508 Hz; accel_act จาก fit ตรงกับคำสั่ง (125.6/125.7 rad/s²)
- **ตัวเลขจาก emulator ไม่ใช่ข้อมูลการทดลอง** ใช้แค่ยืนยันว่า pipeline ถูกต้อง; repeat ใน emulator ได้ค่าเท่ากันทุกครั้ง (ไม่มี noise)
- `MotorXploer_Auto.slx` (hardware) compile ผ่าน แต่ **ยังไม่ได้ทดสอบกับบอร์ดจริง**

---

## 6. PWM Duty (%) input

- `PWM Range` (Constant, หน่วย count ±65535) ถูกเปลี่ยนเป็น **`PWM Duty (%)`** (−100…100 %) และ Slider ถูก bind ใหม่ ช่วง −100…100
- เส้นทางสัญญาณ: `PWM Duty (%)` → `Duty Limit (%)` (±100) → `Duty to PWM Range` (× P.pwmFull/100 = 655.35) → Data Type Conversion6 (single) → Saturation (±65535) → Host Serial Tx in1 — บอร์ดยังได้รับค่า count เหมือนเดิม
- `cfg.pwm.fullScale = 65535` = count ที่เท่ากับ 100 % (อ้างอิงจาก Saturation ±65535 ของไฟล์เดิม) **ควรยืนยันกับบอร์ดจริง**: ตั้ง 50 % แล้วดู duty จริงด้วย oscilloscope ที่ PC7 ถ้าไม่ใช่ 50 % ให้แก้ค่านี้
- Log เพิ่ม 2 คอลัมน์: `duty_cmd_pct` (ค่าที่สั่ง หลัง limit) และ `duty_echo_pct` (= PWM Range (echo) × 100 / fullScale = ค่าที่บอร์ดรับจริง)

## 7. Flow การทำงานของ Simulink (อย่างละเอียด)

### ขั้น 0 — เตรียมครั้งเดียว
| ผู้ใช้ทำ | ระบบทำ |
|---|---|
| ติดตั้ง Waijung, แฟลช `motorxplorer.bin`, ต่อสาย, ตั้ง Vref | — |
| `build_MotorXploer_Auto('hardware')` | คัดลอก `MotorXploer.slx` → ลบ Constant ของ stepper → ใส่ Command Generator, Data Processing, Duty (%), Scopes, To Workspace, ปุ่ม, callback → เก็บ `P` default ลง Model Workspace → เปิด real-time pacing → compile ตรวจ |

### ขั้น 1 — เปิดโมเดล
`PreLoadFcn` เพิ่มโฟลเดอร์ Automation + mlfb เข้า MATLAB path, โหลด `P` จาก Model Workspace

### ขั้น 2 — กดปุ่ม RUN ALL / PILOT
`ClickFcn` → `run_stepper_experiments`: อ่าน config → โหลดโมเดล → สร้างโฟลเดอร์ `Data/<เวลา>_hardware` → แสดง checklist ให้กด Start → ตั้ง flag `stepperAutoRunning` → ล้าง `StepperData`

### ขั้น 3 — ทุก 1 เคส (`stepper_run_single`)
1. **สร้างพารามิเตอร์**: `stepper_make_params` → P (โหมด μ/M-code, f, accel, เวลาแต่ละช่วง, encSign, τ, pwmFull)
2. **สั่ง sim**: `SimulationInput` ใส่ P ลง Model Workspace + StopTime = P.t_end → `sim()`
3. **Initialize**: InitFcn ตั้ง path → compile → MATLAB Function reset ตัวแปร persistent (θ=0) → Host Serial Setup เปิด COM 2 Mbaud
4. **ทุก Ts = 1 ms** (pacing ให้ตรงเวลาจริง):
   - Clock → **Command Generator** → f_cmd, M0–M2, DIR, EN, rst, phase, a_cmd
   - → Data Type Conversion / Saturation → **Host Serial Tx** (packet 0x25 … 0x4E) → STM32: TIM20 สร้าง STEP ที่ PC8, GPIO ตั้ง M0–M2/DIR/EN → DRV8825 → มอเตอร์หมุน → Encoder AMT103 → TIM3 → STM32 คำนวณ ω
   - **Host Serial Rx** ← ω, Load Cell, Current, PWM echo, Stepper Freq echo
   - **Data Processing**: ∫ → θ_cmd, θ_act, error, loss step, LPF ω, α, f at loss, duty % → `logvec` (27 ค่า) → To Workspace `logStep` + Scope 4 ตัว + Display
   - ช่วงเวลา: Homing 1 s (EN=0, f=0, reset) → Run → Decel → Hold 1 s → Disable (EN=1) 0.2 s
5. **Terminate**: ปิด COM, คืน `logStep`; StopFcn เห็น flag จึงไม่ export ซ้ำ
6. **หลังเคส**: แปลง log → struct → คำนวณ metrics + paceRatio → บันทึก `.mat` + `.xlsx` (Data/Metrics/Parameters) → `StepperData.<เคส>`, `stepperLast` → พิมพ์สรุป 1 บรรทัด → พักเย็น 2 s

### ขั้น 4 — ลำดับเคส
Cal (Full: 100/300/500 Hz → encSign, τ) → Exp A (โหมด → ความถี่ → ซ้ำ 3) → Exp B (accel → ซ้ำ 3); ค่า encSign, τ จาก Cal ถูกใช้ทันทีใน A, B

### ขั้น 5 — จบทั้งชุด
`summary.xlsx/.csv` + `StepperSummary` → `stepper_analyze_results` → mean/std (sheet ExpA_mean_std, ExpB_mean_std) → `Figures/*.png, *.fig` → ปลด flag

### กด Run ปกติ (1 เคส)
ใช้ P ใน Model Workspace (default Full 200 Hz) ผ่านขั้น 3.3–3.5 เหมือนกัน แล้ว StopFcn → `stepper_manual_export` → `Data/manual/<เวลา>_<โหมด>_<f>.xlsx` + Workspace; เปลี่ยนเคสได้ด้วย
```matlab
cfg = stepper_lab_config('hardware');
P = stepper_make_params(cfg, struct('exp','A','modeIdx',4,'value',400,'rep',1));  % 1/8, 400 Hz
assignin(get_param('MotorXploer_Auto','ModelWorkspace'), 'P', P);
set_param('MotorXploer_Auto','StopTime',num2str(P.t_end));
```
