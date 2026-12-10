"""Build the offline personal-use APK on Windows using JDK 17 and Android SDK 35."""
from pathlib import Path
import argparse
import hashlib
import os
import secrets
import shutil
import subprocess
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parent
TOOLS = Path(tempfile.gettempdir()) / "magic6-apk-tools"


def locate(name, pattern):
    return next((TOOLS / name).glob(pattern), None)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--jdk", type=Path, default=locate("jdk", "*/bin/java.exe"))
    parser.add_argument("--android-jar", type=Path, default=locate("platform", "*/android.jar"))
    parser.add_argument("--build-tools", type=Path, default=locate("build", "*/aapt2.exe"))
    parser.add_argument("--driver-aar", type=Path, default=TOOLS / "usb.zip")
    args = parser.parse_args()
    if not all([args.jdk, args.android_jar, args.build_tools]):
        parser.error("Supply --jdk (java.exe), --android-jar and --build-tools (aapt2.exe)")
    java = args.jdk.resolve()
    sdk = args.build_tools.resolve().parent
    android = args.android_jar.resolve()
    if hashlib.sha256(args.driver_aar.read_bytes()).hexdigest() != "9e9c0538ecb65e63585a49e0a4e7e36d7ac4d0b33e55f2f773297b0fa656f072":
        raise ValueError("Expected the pinned usb-serial-for-android 3.9.0 AAR")
    keys = Path(os.environ["LOCALAPPDATA"]) / "ChassisControlAndroid" / "signing"
    keys.mkdir(parents=True, exist_ok=True)
    secret = keys / "password"
    keystore = keys / "chassis.p12"
    if not secret.exists():
        if keystore.exists():
            raise RuntimeError("Restore the password for the existing signing key")
        secret.write_text(secrets.token_urlsafe(32), encoding="ascii")
    env = {**os.environ, "CHASSIS_KEY_PASS": secret.read_text(encoding="ascii").strip()}

    def run(*cmd):
        subprocess.run([str(arg) for arg in cmd], env=env, check=True)

    if not keystore.exists():
        run(java.with_name("keytool.exe"), "-genkeypair", "-noprompt", "-keystore", keystore,
            "-storepass:env", "CHASSIS_KEY_PASS", "-alias", "chassis", "-keyalg", "RSA",
            "-keysize", "3072", "-validity", "10000", "-dname", "CN=Chassis Local")
    with tempfile.TemporaryDirectory() as folder:
        tmp = Path(folder)
        assets = tmp / "assets"
        assets.mkdir()
        web = ROOT.parent / "ChassisControlWeb"
        page = (web / "index.html").read_text(encoding="utf-8")
        marker = '<script src="imu.js"></script>'
        assert page.count(marker) == 1
        (assets / "index.html").write_text(page.replace(marker, '<script src="usb.js"></script>\n  '+marker), encoding="utf-8")
        for src in [web / "imu.js", ROOT / "usb.js", ROOT / "USB-DRIVER-LICENSE.txt"]:
            shutil.copy(src, assets)
        with zipfile.ZipFile(args.driver_aar) as driver:
            jar = Path(driver.extract("classes.jar", tmp))
        classes = tmp / "classes"
        classes.mkdir()
        run(java.with_name("javac.exe"), "-encoding", "UTF-8", "-source", "8", "-target", "8",
            "-bootclasspath", os.pathsep.join(map(str, [android, sdk / "core-lambda-stubs.jar"])),
            "-classpath", jar, "-d", classes, ROOT / "MainActivity.java")
        run(java, "-cp", sdk / "lib/d8.jar", "com.android.tools.r8.D8", "--min-api", "26",
            "--lib", android, "--output", tmp, jar, *classes.rglob("*.class"))
        apk = tmp / "base.apk"
        run(sdk / "aapt2.exe", "link", "-o", apk, "-I", android, "--manifest", ROOT / "AndroidManifest.xml", "-A", assets)
        with zipfile.ZipFile(apk, "a") as z:
            z.write(tmp / "classes.dex", "classes.dex")
        aligned = tmp / "aligned.apk"
        run(sdk / "zipalign.exe", "-f", "4", apk, aligned)
        signer = sdk / "lib/apksigner.jar"
        signed = tmp / "signed.apk"
        run(java, "-jar", signer, "sign", "--ks", keystore, "--ks-pass", "env:CHASSIS_KEY_PASS",
            "--v4-signing-enabled", "false", "--out", signed, aligned)
        run(java, "-jar", signer, "verify", "--verbose", signed)
        shutil.copyfile(signed, ROOT / "ChassisControl.apk")


if __name__ == "__main__":
    main()
