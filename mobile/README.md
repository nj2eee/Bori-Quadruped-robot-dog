# Bori mobile controller

[View the interface](../README.md#bori-for-android) · [Download the signed Android 1.7 APK](https://github.com/nj2eee/Bori-Quadruped-robot-dog/releases/download/bori-android-v1.7/Bori.apk)

Bori controls the ROS 2 PyBullet simulator only. Use a trusted private network. The connection uses unencrypted HTTP. Keep the pairing URL, QR image and logs private. Never forward these ports to the internet.

## Start the simulator

Follow the [Ubuntu 26.04 setup](../README.md#ubuntu-2604-quick-start) first. From the repository root in Ubuntu, replace the example IP with the simulator machine’s private IPv4 address from `hostname -I`.

```bash
source /opt/ros/lyrical/setup.bash
./tools/bori build --packages-up-to bori_bringup
export BORI_BIND=192.168.64.4
./mobile/start pilot
```

Leave the terminal open. The default is headless, with local ROS discovery on domain 90. For a graphical window in UTM, try `LIBGL_ALWAYS_SOFTWARE=1 BORI_MOBILE_GUI=true ./mobile/start pilot`. To watch a running session from another Ubuntu terminal, use `./mobile/view`.

## Pair your phone

Install the APK on Android 8 or later. Open the connection panel. If your phone can reach Ubuntu directly, paste the entire printed URL including the fragment after `#` on port 8090. You can also open that link in a browser for the web controls.

### Mac and UTM

1. Connect the Mac and phone to the same private network. Use a running UTM guest with the guest agent available. Install JDK 17 on the Mac for QR generation.
2. From the repository root on the Mac, run `python3 mobile/auto_relay.py 'Your VM name'`. Paste the Ubuntu pairing URL at the hidden prompt. The relay uses Wi-Fi interface `en0` by default. Set `BORI_INTERFACE` if needed.
3. Open `~/Bori-Pair.png` on the Mac. In Bori, choose **Scan QR code**, allow camera access and scan it. Keep the relay running.
4. Tap **Enable** after connecting. The app remembers a successful pairing. It can rediscover a changed Mac address when the network permits UDP broadcast and TCP connections on port 8092. Reconnecting locks drive.

Every simulator restart creates a new code. Restart the relay with the new URL and pair again. Stop the simulator and relay with Ctrl+C when finished.

## Controls

- **Drive** uses the left stick to move or strafe and the right stick to turn. Release to stop. **STOP** locks driving. A trick already in progress may finish.
- **Skills** offers postures, tricks, ball tracking and expressions. Tap the microphone once and allow recording for offline English commands. The APK includes the speech model.
- **Sensors** shows motion guard status, orientation, foot contacts and position history.
- Drag the yellow robot to rotate the preview. Use **HP cam** to switch to the optional webcam feed.

### Twist

Stop Pilot and run `./mobile/start twist` in the same shell with `BORI_BIND` still set. Pair again, center both sticks and tap **Enable**. Hold **Twist left** or **Twist right**, or push the front and rear sticks horizontally in opposite directions. Release to recenter. Pilot turns while driving. Twist rotates the body in place.

Use `./mobile/start course` for the obstacle course or `./mobile/start look` for the separate Look experiment.

## Optional HP webcam

Pass the HP Webcam 1300 through UTM to Ubuntu. On the Mac, generate a private key once with `(umask 077 && openssl rand -hex 32 > ~/.bori-camera-key)`. Copy it privately to the same location under the Ubuntu user's home directory with permissions 600. Keep it out of the repository.

Install OpenCV for Python in Ubuntu and run `python3 mobile/hp_preview.py` as a non-root user with video device access. Allow TCP 8093 only from the Mac. Restart the relay so it reads the key. Toggle **HP cam** in Drive. The phone’s own camera is used for QR scanning.

## Update without uninstalling

Open the signed APK download on Android and confirm the update. Keep the existing app installed to retain pairing.

For the in-app update scanner, serve a newer APK signed with the same key from the Mac. Put only `Bori.apk` in a dedicated folder. Run these commands from the repository root, adjusting the Wi-Fi interface if necessary.

```bash
ip=$(ipconfig getifaddr en0)
printf 'http://%s:8091/Bori.apk' "$ip" | python3 mobile/pairing.py "$HOME/Bori-Update-QR.png"
python3 -m http.server 8091 --bind "$ip" --directory "$HOME/Bori-Update"
```

Use `~/Bori-Update` as the dedicated folder. Scan `~/Bori-Update-QR.png` with the app update scanner and confirm installation in Android. Stop the server with Ctrl+C. The update scanner accepts local HTTP downloads on port 8091. Use the browser for GitHub downloads.

## Developer checks

Run `python3 mobile/test_pilot.py` and `node mobile/test.cjs` from the repository root. The browser test needs Playwright and Chromium. Set `BROWSER_PATH` to use an existing Chromium executable. Set `BORI_SCREENSHOTS="$PWD/docs/mobile"` when running the browser test to refresh the gallery with test data.

To build, set absolute paths for `JAVA_HOME` (JDK 17), `BUILD_TOOLS` (Android SDK 35.0.1 directory), `ANDROID_JAR` (platform 35 android.jar), `SIGN_DIR` and `OUTPUT` (APK path). Run `bash mobile/android/build.sh`. The build fetches and verifies the speech dependencies listed in [dependencies.py](android/dependencies.py). See the [speech notices](android/speech/NOTICE.txt) and [ZXing license](android/ZXing-LICENSE.txt).

Keep your own signing files `bori.p12` and `pass` in a private directory outside the checkout. A different signing key cannot update the published APK in place.
