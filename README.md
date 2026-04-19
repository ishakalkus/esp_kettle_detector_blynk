# Smart Kettle Status Detector with Edge Impulse and IMU

An end-to-end TinyML project that transforms a standard water kettle into a smart, self-monitoring appliance using an **ESP32-S3**, an **MPU6050 IMU**, **Edge Impulse** for on-device anomaly detection, and **Blynk IoT** for real-time cloud monitoring.

By analyzing the micro-vibrations generated during the heating process, this firmware accurately classifies the kettle's state (e.g., *Idle*, *Heating*, *Boiling*) and detects abnormal physical behaviors (e.g., dry boiling vibrations, being bumped) without any direct temperature probes or liquid contact!

---

## Features
* **100Hz I2C Data Acquisition:** Precision polling of the MPU6050 via the ESP-IDF v5.x I2C Master API.
* **Locally Embedded TinyML:** Full C++ Edge Impulse inference pipeline running entirely on the ESP32-S3 (no cloud latency).
* **Hardware-Accelerated DSP:** Leverages ESP-DSP and ESP-NN optimized assembly kernels for ultra-fast FFT signal processing.
* **Native Blynk MQTT Integration:** securely pushes live classification labels and anomaly scores to a Blynk Web/Mobile Dashboard using native ESP-IDF MQTT protocols.
* **Kconfig Secret Management:** No hardcoded credentials. Wi-Fi and Blynk tokens are managed safely via `menuconfig`.

---

## Hardware Requirements & Wiring

- **Microcontroller:** ESP32-S3 Development Board or other ESP32s
- **Sensor:** MPU6050 (6-axis Accelerometer and Gyroscope)
- **Miscellaneous:** Jumper wires, mounting tape (to attach the IMU to the kettle base).

### Connection Diagram

```mermaid
flowchart LR
    subgraph ESP32-S3
        SDA[GPIO 8 - SDA]
        SCL[GPIO 9 - SCL]
        VCC[3.3V]
        GND[GND]
    end
    
    subgraph MPU6050
        M_SDA[SDA]
        M_SCL[SCL]
        M_VCC[VCC]
        M_GND[GND]
    end
    
    VCC --> M_VCC
    GND --> M_GND
    SDA <--> M_SDA
    SCL --> M_SCL
```

> [!IMPORTANT]
> The MPU6050 must be physically mounted directly to the exterior of the kettle (or its heating base) using rigid double-sided tape. Loose mounting will aggressively pollute the IMU vibration data.

---

## Firmware Architecture

The firmware is built directly on the **ESP-IDF v5.4** framework, utilizing FreeRTOS tasks to separate data polling from network transport.

```mermaid
sequenceDiagram
    participant IMU as MPU6050
    participant Task as IMU Inference Task
    participant EI as Edge Impulse SDK
    participant Broker as Blynk MQTT (blynk.cloud)

    loop Every 10ms (100Hz)
        Task->>IMU: Read Accel/Gyro registers
        IMU-->>Task: Raw 6-axis data
        Task->>Task: Scale to `g` and `deg/s`
        Task->>Task: Append to circular buffer
        
        alt Buffer Full (Window Length Met)
            Task->>EI: run_classifier()
            Note over EI: ESP-DSP FFT + Neural Network
            EI-->>Task: Classification Labels & Anomaly Score
            Task->>Broker: Publish Highest Label to `ds/Kettle Status`
            Task->>Broker: Publish Float to `ds/Anomaly Score`
        end
    end
```

---

## Reproducing the Project

### 1. Data Acquisition
All training data was harvested using a dedicated script located in the `/data_acquisition` repository folder. The ESP32-S3 was configured to simply stream raw MPU6050 data over serial, which was captured into `.csv` files during various real-world kettle operations:
* **Idle** (Sitting quietly, ambient noise)
* **Heating** (Low-frequency rolling boil buildup)
* **Boiling** (High-frequency, chaotic physical shaking)
* **Anomalies** (Bumping the kettle, empty-boil rattling)

### 2. Edge Impulse Model Training
1. The collected `.csv` data was uploaded to an [Edge Impulse](https://www.edgeimpulse.com/) project.
2. The processing block utilized **Spectral Analysis (FFT)**, extracting frequency peaks from the vibrations.
3. The Neural Network outputted classification states, alongside a K-Means Anomaly Detection block to catch wildly out-of-distribution vibrations.
4. The final model was exported as a **C++ Library** and extracted into this repository under `components/ei_model`.

### 3. Blynk Dashboard Setup
1. Log into your [Blynk Console](https://blynk.cloud/).
2. Create a Template and add two **Virtual Pin Datastreams**:
   * **Name:** `Kettle Status` | **Data Type:** String
   * **Name:** `Anomaly Score` | **Data Type:** Double
3. Go to the Web Dashboard and map a **Label Widget** to Kettle Status, and a **Gauge Widget** to Anomaly Score.
4. Create a new device from the template to acquire your `BLYNK_AUTH_TOKEN`.

![Blynk Web Dashboard](blynk_dashboard.png)


---

## Building & Flashing

### Environment Setup
Ensure you have **ESP-IDF v5.4** installed and exported in your environment.

```bash
cd kettle_detector
```

### Configure Credentials
We use the native `menuconfig` UI to securely store your Wi-Fi and Blynk credentials without pushing them to source control.

```bash
idf.py menuconfig
```
1. Navigate to **Example Connection Configuration** and set your Wi-Fi SSID and Password.
2. Navigate to **Blynk Configuration** and paste your `BLYNK_AUTH_TOKEN`.
3. Press `S` to save, and `Q` to quit.

### Flash and Monitor
```bash
idf.py build flash monitor
```

Once the terminal outputs `MQTT_EVENT_CONNECTED`, your ESP32-S3 is live. Open your Blynk dashboard and watch the IMU interpret the exact state of your kettle in real-time!

---

## License
This project is open-source and free to be adapted or modified for your own TinyML endeavors. The Edge Impulse SDK component generated for this project is subject to the Edge Impulse community licenses.
