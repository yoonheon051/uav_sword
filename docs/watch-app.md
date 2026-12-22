# 워치 앱

[README](../README.md) · [English](watch-app.en.md)

## 워치 앱 빌드와 설치

> 갤럭시 워치4부터는 OS가 **Wear OS(손목용 안드로이드)**라서 **Android Studio**로 개발한다.
> 삼성 *Watch Face Studio*는 워치페이스 디자인 전용이고, *Tizen Studio*는 워치3 이하용이라 이 프로젝트에는 쓰지 않는다.

```mermaid
flowchart TD
    A["Android Studio 설치<br/>Setup Wizard: Standard"] --> B["File → Open<br/>uav_sword\watch-app 폴더"]
    B --> C{"Gradle Sync 성공?"}
    C -- "android-34 없음" --> C1["SDK Manager<br/>Android 14 (API 34) 설치"] --> C
    C -- "예" --> D["Build → Make Project<br/>BUILD SUCCESSFUL 확인"]
    D --> E["워치 개발자 모드<br/>소프트웨어 버전 7번 탭"]
    E --> F["ADB 디버깅 · 무선 디버깅 켜기<br/>PC와 같은 Wi-Fi"]
    F --> G{"처음 연결?"}
    G -- "예" --> H["adb pair IP:페어링포트<br/>6자리 코드 입력"]
    G -- "아니오" --> I
    H --> I["adb connect IP:연결포트<br/>(페어링 포트와 다름)"]
    I --> J["adb devices 로 확인"]
    J --> K["기기 목록에서 SM-R870 선택<br/>▶ Run"]
```

### 빌드
1. [Android Studio](https://developer.android.com/studio)를 설치한다. 처음 실행할 때 Setup Wizard에서 **Standard**를 고른다.
2. **File → Open**에서 반드시 **`uav_sword\watch-app` 폴더**를 연다. 저장소 최상위 폴더를 열면 프로젝트로 인식되지 않는다.
3. 오른쪽 아래 **Gradle Sync**가 끝날 때까지 기다린다. 처음에는 5~10분쯤 걸린다.
   - *Failed to find target android-34*가 뜨면 **Tools → SDK Manager**에서 **Android 14 (API 34)**를 설치한다.
   - *AGP Upgrade Assistant*는 닫아도 된다.
4. **Build → Make Project** (`Ctrl+F9`)를 누르고, **Build Output** 탭에 `BUILD SUCCESSFUL`이 뜨는지 확인한다.
   - Build Analyzer의 *Configuration cache*, *Windows Defender* 경고는 속도 관련 권장 사항이라 무시해도 된다.

### 워치 개발자 모드
1. 워치에서 **설정 → 워치 정보 → 소프트웨어 정보 → 소프트웨어 버전**을 7번 탭한다.
2. **설정 → 개발자 옵션**에서 **ADB 디버깅**과 **무선 디버깅**을 켠다.
3. PC와 워치를 **같은 Wi-Fi**에 연결한다. 회사나 학교 Wi-Fi처럼 기기끼리 통신이 막혀 있으면 폰 핫스팟에 둘 다 연결한다.

### 무선 연결 (PowerShell 사용)
워치4는 구버전 무선 디버깅(*ADB Wi-Fi v1.0*)이라 Android Studio의 **Pair Devices Using Wi-Fi** 창이 *Waiting for ... to enter pairing mode*에서 멈춘다. 그래서 **PowerShell에서 직접 연결한다.**

**① 페어링 (처음 한 번만)**
워치에서 **무선 디버깅 → 새 기기 페어링**을 누르면 화면에 두 가지가 나온다.
```
Wi-Fi 페어링 코드     ######              ← 6자리 코드
IP 주소 및 포트       192.168.x.x:PPPPP   ← 페어링용 주소
```
그 주소로 페어링을 시작한다.
```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" pair 192.168.x.x:PPPPP
```
`Enter pairing code:`에는 **포트 번호가 아니라 6자리 코드**를 넣는다. 이 화면이 열려 있는 동안에만 코드가 유효하다.

**② 연결 (매번)**
워치의 **무선 디버깅 첫 화면**에 나온 IP:포트로 연결한다. 이 포트는 페어링 포트와 **다르다.**
```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" connect 192.168.x.x:CCCCC
```
연결됐는지 확인한다.
```powershell
& "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" devices
```

**③ 설치**
Android Studio 위쪽 기기 목록에서 **SM-R870**(워치4)을 고르고 **▶ Run**을 누른다.
기본으로 선택된 *Medium Phone* 같은 에뮬레이터를 고르면 안 된다. 이 앱은 워치 전용이다.

> 무선 디버깅을 껐다 켜면 연결 포트가 바뀐다. 그때는 ②만 새 포트로 다시 하면 된다.
