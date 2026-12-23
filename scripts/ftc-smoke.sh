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
export ANDROID_SERIAL=emulator-5554

cleanup() {
  local status=$?
  if (( status != 0 )); then
    tail -100 "$RUNNER_TEMP/emulator.log"
    if kill -0 "$emulator_pid" 2>/dev/null; then
      timeout 10 adb logcat -d -b crash || echo "Crash log unavailable" >&2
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
adb shell input keyevent KEYCODE_MENU
adb install -g "$apk"

package=com.qualcomm.ftcrobotcontroller
activity=org.firstinspires.ftc.robotcontroller.internal
adb shell am start -W -n "$package/$activity.PermissionValidatorWrapper"

# A live permission dialog alone is insufficient. Wait for the controller itself.
controller_resumed() {
  adb shell dumpsys activity activities | grep -F 'mResumedActivity' | grep -F "$package/$activity.FtcRobotControllerActivity"
}
for attempt in {1..30}; do
  if controller_resumed; then
    pid=$(adb shell pidof "$package")
    sleep 10
    if [[ -z "$pid" || $(adb shell pidof "$package") != "$pid" ]] || ! controller_resumed; then
      echo "Robot Controller stopped, restarted or left the foreground" >&2
      exit 1
    fi
    exit 0
  fi
  sleep 2
done
echo "Robot Controller did not reach the foreground" >&2
exit 1
