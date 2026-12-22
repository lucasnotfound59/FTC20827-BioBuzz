#!/usr/bin/env bash
# Run only on an ephemeral GitHub-hosted Linux runner, never on a robot.
set -euo pipefail
[[ ${GITHUB_ACTIONS:-} == true && ${RUNNER_OS:-} == Linux ]]

apk=TeamCode/build/outputs/apk/debug/TeamCode-debug.apk
test -s "$apk"

# The FTC APK contains ARM libraries. This Android 11 image supports ARM translation.
image='system-images;android-30;google_apis;x86_64'
sdkmanager "emulator" "$image"
echo no | avdmanager create avd --name ftc --package "$image"
sudo chown "$(id -u)" /dev/kvm
"$ANDROID_HOME/emulator/emulator" -avd ftc -port 5554 -no-window -no-audio \
  -no-snapshot -no-boot-anim -gpu swiftshader_indirect -accel on > "$RUNNER_TEMP/emulator.log" 2>&1 &
emulator_pid=$!
export ANDROID_SERIAL=emulator-5554

cleanup() {
  if (( $? != 0 )); then
    tail -100 "$RUNNER_TEMP/emulator.log"
    timeout 10 adb logcat -d -b crash
  fi
  kill "$emulator_pid"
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
    [[ -n "$pid" && $(adb shell pidof "$package") == "$pid" ]]
    controller_resumed
    exit 0
  fi
  sleep 2
done
echo "Robot Controller did not reach the foreground" >&2
exit 1
