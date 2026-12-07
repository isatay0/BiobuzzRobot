# 01 — Android Studio setup and pushing code over Wi-Fi

## A. One-time setup on your laptop

1. **Android Studio**: the FTC SDK 12.0 needs **Android Studio Narwhal 3 Feature Drop or newer**.
2. **Open the project**: `File → Open…` → choose the `BiobuzzRobot` folder (the one containing `settings.gradle`).
   Open the folder, not a single file.
3. **Wait for Gradle sync** (bottom status bar). The first time it downloads the SDK, Pedro, Panels and Sloth.
   You need internet for this, so do it at home or school, not on the robot Wi-Fi.
   - If sync complains about the JDK: `Settings → Build, Execution, Deployment → Build Tools → Gradle →
     Gradle JDK` → choose the bundled **JetBrains Runtime (jbr-21)**.
   - If sync fails only because of Sloth, see the note at the top of `TeamCode/build.gradle`. You can remove
     Sloth and everything else keeps working.
4. **Build once**: `Build → Make Project`. "BUILD SUCCESSFUL" means the code compiles.
5. **Don't keep the project in OneDrive or Google Drive.** Synced folders lock build files and break builds.
   `C:\FTC\BiobuzzRobot` is a good place.

## B. Getting code onto the robot

### Option 1: USB cable (the first time, or if Wi-Fi fails)
Plug the laptop into the Control Hub's USB-C port. In the device dropdown at the top it shows
"REV Robotics Control Hub". Choose the **TeamCode** run configuration and press the green **Run ▶** button.

### Option 2: Wi-Fi, no cable
The Control Hub runs its own Wi-Fi network, and Android Studio can install code over it using **ADB over Wi-Fi**.

1. Connect the laptop to the **robot's Wi-Fi** (network name like `1234-RC`, password on the Driver Hub:
   `Settings → Program & Manage`, or the Control Hub label).
2. Open the **Terminal** tab at the bottom of Android Studio and type:
   ```
   adb connect 192.168.43.1:5555
   ```
   It should say `connected to 192.168.43.1:5555`.
   If `adb` is "not recognized", use the full path:
   `%LOCALAPPDATA%\Android\Sdk\platform-tools\adb connect 192.168.43.1:5555` (Windows) or
   `~/Library/Android/sdk/platform-tools/adb connect 192.168.43.1:5555` (Mac).
3. The device dropdown shows the Control Hub. Press **Run ▶** (TeamCode). The full install takes 30–60 s.
4. While you're on the robot Wi-Fi you have no internet. Gradle can't download anything, so sync first at home.

Useful pages on the robot Wi-Fi:

| Address | What |
|---|---|
| http://192.168.43.1:8080 | Control Hub "Program & Manage": logs, config, firmware, OnBot Java |
| http://192.168.43.1:8001 | **Panels**: live tuning and graphs |
| http://192.168.43.1:10158 | **Pedro AutoTune** |

### Option 3: Sloth, about 2 seconds per upload
Sloth sends only the changes in `TeamCode` instead of reinstalling the whole app.

One-time setup:
1. Do one normal full install first (Option 1 or 2).
2. Delete OnBot Java files and External Libraries from the robot (Program & Manage page). Sloth 0.3.2 crashes when they exist.
3. Top bar → run configuration dropdown → **Edit Configurations…** → **+** → **Gradle**.
   Name: `deploySloth`. Run: `deploySloth`. Gradle project: `:TeamCode`. Click OK.
   Android Studio won't auto-complete the task name. Just type it.
4. Select the **TeamCode** configuration → **Before launch** → **+** → **Run Gradle task** → project
   `:TeamCode`, task `removeSlothRemote`. Move it to the top. This makes full installs clean up old Sloth code first.

Every day:
- Change code → pick **deploySloth** → **Run ▶** → **stop and restart the OpMode** (Sloth swaps the code when an OpMode ends).
- Do a **full install** (TeamCode ▶) instead when you change a `build.gradle` file or a library, change code outside
  `teamcode`, or see something strange after a Sloth deploy.

## C. Driver Hub configuration
On the Driver Hub: `⋮ → Configure Robot → New` (or edit), scan, then name every device exactly as in the
table in [README_TEAM.md](../README_TEAM.md). Save, then **Activate** that configuration. A typo here
(`rfd` instead of `Rfd`) is the most common cause of "the OpMode crashes on INIT".

## D. Git (save your work, share with the team)
- Commit after every working session: in Android Studio use **Git → Commit**, write what changed and what you
  tested, then **Push**.
- Before a competition, create a tag or branch called `competition-<date>` so you can always get back to code that worked.
- Never commit `local.properties` or `build/` folders. `.gitignore` already handles this.

## E. Troubleshooting

| Problem | Fix |
|---|---|
| "Unable to find a hardware device with name …" | The name in the Driver Hub configuration doesn't match the code (capital letters matter) |
| OpMode not in the list | Is it `@TeleOp`/`@Autonomous`? Did the install finish? Restart the Robot Controller app |
| `adb connect` times out | Is the laptop on the robot Wi-Fi? Turn the Control Hub off and on. Try USB once |
| Gradle: "Could not resolve …" | No internet (are you on the robot Wi-Fi?). Sync again with internet |
| Sloth "unable to load class" | OnBot Java files or External Libraries are on the robot: step B3.2 |
| Robot drives the wrong way | `TEST: Hardware Check`, then fix the direction in `pedro/Constants.java` |
| Code changed but the robot does the old thing | Sloth: restart the OpMode. Otherwise do a full install |
