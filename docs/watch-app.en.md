# Watch app

[README](../README.en.md) · [한국어](watch-app.md)

## Building and installing the watch app

> From the Galaxy Watch4 on, the OS is **Wear OS (Android for the wrist)**, so development uses **Android Studio**.
> Samsung *Watch Face Studio* is only for watch-face design and *Tizen Studio* is for Watch3 and earlier; neither is used here.

```mermaid
flowchart TD
    A["Install Android Studio<br/>Setup Wizard: Standard"] --> B["File → Open<br/>uav_sword\watch-app folder"]
    B --> C{"Gradle Sync succeeded?"}
    C -- "android-34 missing" --> C1["SDK Manager<br/>install Android 14 (API 34)"] --> C
    C -- "yes" --> D["Build → Make Project<br/>check BUILD SUCCESSFUL"]
    D --> E["Watch developer mode<br/>tap software version 7 times"]
    E --> F["Turn on ADB debugging · wireless debugging<br/>same Wi-Fi as the PC"]
    F --> G{"First connection?"}
    G -- "yes" --> H["adb pair IP:pairing-port<br/>enter the 6-digit code"]
    G -- "no" --> I
    H --> I["adb connect IP:connect-port<br/>(different from the pairing port)"]
    I --> J["check with adb devices"]
    J --> K["pick SM-R870 in the device list<br/>▶ Run"]
```

### Build
1. Install [Android Studio](https://developer.android.com/studio). On first launch choose **Standard** in the Setup Wizard.
2. In **File → Open**, open the **`uav_sword\watch-app` folder**. Opening the repository root is not recognized as a project.
3. Wait for **Gradle Sync** (bottom right) to finish. The first time takes about 5–10 minutes.
   - If *Failed to find target android-34* appears, install **Android 14 (API 34)** in **Tools → SDK Manager**.
   - The *AGP Upgrade Assistant* can be closed.
4. Press **Build → Make Project** (`Ctrl+F9`) and check that the **Build Output** tab shows `BUILD SUCCESSFUL`.
   - Build Analyzer warnings about *Configuration cache* or *Windows Defender* are speed recommendations and can be ignored.

### Watch developer mode
1. On the watch, tap **Settings → About watch → Software information → Software version** 7 times.
2. In **Settings → Developer options**, turn on **ADB debugging** and **Wireless debugging**.
3. Connect the PC and the watch to the **same Wi-Fi**. If the network blocks device-to-device traffic (company or school Wi-Fi), connect both to a phone hotspot.

### Wireless connection (using PowerShell)
The Watch4 uses the old wireless debugging (*ADB Wi-Fi v1.0*), so Android Studio's **Pair Devices Using Wi-Fi** dialog stops at *Waiting for ... to enter pairing mode*. **Connect directly from PowerShell instead.**

**① Pair (once)**
On the watch, tap **Wireless debugging → Pair new device**. The screen shows two things.
```
Wi-Fi pairing code     ######              ← 6-digit code
IP address & port      192.168.x.x:PPPPP   ← pairing address
```
Start pairing with that address.
```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" pair 192.168.x.x:PPPPP
```
At `Enter pairing code:` type **the 6-digit code, not the port number**. The code is valid only while that screen is open.

**② Connect (every time)**
Connect to the IP:port shown on the **first wireless-debugging screen**. This port is **different** from the pairing port.
```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" connect 192.168.x.x:CCCCC
```
Check the connection.
```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" devices
```

**③ Install**
Pick **SM-R870** (Watch4) in Android Studio's device list at the top and press **▶ Run**.
Do not pick an emulator such as the default *Medium Phone*. The app is watch-only.

> Turning wireless debugging off and on changes the connect port. Then repeat only ② with the new port.
