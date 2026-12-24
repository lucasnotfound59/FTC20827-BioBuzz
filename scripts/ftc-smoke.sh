#!/usr/bin/env bash
# Run only on an ephemeral GitHub-hosted Linux runner, never on a robot.
set -euo pipefail
if [[ ${GITHUB_ACTIONS:-} != true || ${RUNNER_OS:-} != Linux ]]; then
  echo "This check requires a Linux GitHub Actions runner" >&2
  exit 1
fi

apk=TeamCode/build/outputs/apk/debug/TeamCode-debug.apk
test -s "$apk"

# The FTC APK contains ARM libraries. This Android 11 image supports ARM translation.
image='system-images;android-30;google_apis;x86_64'
sdkmanager "emulator" "$image"
# Keep avdmanager and the emulator on the same AVD directory across runner images.
export ANDROID_USER_HOME="$HOME/.android"
export ANDROID_EMULATOR_HOME="$ANDROID_USER_HOME"
export ANDROID_AVD_HOME="$ANDROID_USER_HOME/avd"
mkdir -p "$ANDROID_AVD_HOME"
avdmanager create avd --name ftc --package "$image" --device pixel_2 <<< no
"$ANDROID_HOME/emulator/emulator" -list-avds | grep -Fx ftc
sudo chown "$(id -u)" /dev/kvm
"$ANDROID_HOME/emulator/emulator" -avd ftc -port 5554 -no-window -no-audio \
  -no-snapshot -no-boot-anim -gpu swiftshader_indirect -accel on > "$RUNNER_TEMP/emulator.log" 2>&1 &
emulator_pid=$!
diagnostics="$RUNNER_TEMP/ftc-diagnostics"
export ANDROID_SERIAL=emulator-5554

cleanup() {
  local status=$?
  if (( status != 0 )); then
    tail -100 "$RUNNER_TEMP/emulator.log"
    mkdir -p "$diagnostics"
    cp "$RUNNER_TEMP/emulator.log" "$diagnostics/"
    if kill -0 "$emulator_pid" 2>/dev/null; then
      timeout 10 adb logcat -d -b crash || echo "Crash log unavailable" >&2
      timeout 20 adb logcat -d -b all > "$diagnostics/logcat.txt" || echo "Logcat unavailable" >&2
      timeout 10 adb shell dumpsys activity activities > "$diagnostics/activities.txt" \
        || echo "Activity state unavailable" >&2
      timeout 10 adb exec-out screencap -p > "$diagnostics/screen.png" || echo "Screenshot unavailable" >&2
    fi
  fi
  if kill -0 "$emulator_pid" 2>/dev/null; then
    kill "$emulator_pid"
  fi
  exit "$status"
}
trap cleanup EXIT

timeout 90 adb wait-for-device
timeout 240 bash -c 'until [[ $(adb shell getprop sys.boot_completed) == 1 ]]; do sleep 2; done'
# sys.boot_completed is set a few seconds before Android sends BOOT_COMPLETED. An app installed in
# between receives it, and the FTC SDK's RunOnBoot then exits the Robot Controller on anything but
# a Control Hub. The receivers are chosen when the broadcast is sent, so install after that.
boot_broadcast_sent() {
  local events
  events=$(timeout 2 adb logcat -d -b events) || return 1
  [[ "$events" == *'uc_send_user_broadcast'*'android.intent.action.BOOT_COMPLETED]'* ]]
}
boot_broadcast_deadline=$((SECONDS + 120))
until boot_broadcast_sent; do
  if (( SECONDS >= boot_broadcast_deadline )); then
    echo "::warning::BOOT_COMPLETED was not seen in the log; the Robot Controller may exit once"
    break
  fi
  sleep 2
done
adb shell input keyevent KEYCODE_MENU
adb install -g "$apk"

package=com.qualcomm.ftcrobotcontroller
activity=org.firstinspires.ftc.robotcontroller.internal
# Clear boot-time entries so the crash check below only sees this app's run.
adb logcat -b all -c || echo "Could not clear the boot log" >&2
adb shell am start -W -n "$package/$activity.PermissionValidatorWrapper"

# A live permission dialog alone is insufficient. Wait for the controller itself.
controller_resumed() {
  adb shell dumpsys activity activities | grep -F 'mResumedActivity' | grep -F "$package/$activity.FtcRobotControllerActivity"
}
controller_crashed() {
  local log
  log=$(adb logcat -d -b crash)
  [[ "$log" == *"$package"* ]]
}
for attempt in {1..30}; do
  if controller_crashed; then
    echo "Robot Controller crashed during startup" >&2
    exit 1
  fi
  if controller_resumed; then
    pid=$(adb shell pidof "$package")
    sleep 10
    if [[ -z "$pid" || $(adb shell pidof "$package") != "$pid" ]] || ! controller_resumed; then
      echo "Robot Controller stopped, restarted or left the foreground" >&2
      exit 1
    fi
    if controller_crashed; then
      echo "Robot Controller crashed after startup" >&2
      exit 1
    fi
    exit 0
  fi
  # Right after boot the launcher can cover the app. Start it again, but never after a crash.
  if (( attempt % 10 == 0 && attempt < 30 )); then
    echo "::warning::Robot Controller is not in the foreground; starting it again (attempt $attempt)"
    adb shell am start -n "$package/$activity.PermissionValidatorWrapper"
  fi
  sleep 2
done
echo "Robot Controller did not reach the foreground" >&2
exit 1
