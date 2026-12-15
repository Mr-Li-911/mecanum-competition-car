"""Android SDK 35 + JDK 17, no Gradle/network required. Debug signature only."""
import os
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile
from hashlib import sha256

root = Path(__file__).resolve().parent
sdk = Path(os.environ["ANDROID_HOME"])
tools = sdk/"build-tools"/"35.0.0"
jar = sdk/"platforms"/"android-35"/"android.jar"
key = Path.home()/".android"/"debug.keystore"
out = root/"build"
out.mkdir(exist_ok=True)
version = "1.5.0"
version_code = 10500
apk = out/("RoutePad-" + version + ".apk")

def run(*cmd):
    subprocess.run([str(s) for s in cmd],check=True,cwd=root)

with TemporaryDirectory(dir=out) as work:
    work=Path(work)
    classes=work/"classes"
    classes.mkdir()
    run(tools/"aapt2","compile","--dir","res","-o",work/"res.zip")
    run(tools/"aapt2","link","--manifest","AndroidManifest.xml","-I",jar,
        "--min-sdk-version","24","--target-sdk-version","34","--version-code",str(version_code),
        "--version-name",version,"-o",work/"base.apk",work/"res.zip")
    run("javac","--release","8","-encoding","UTF-8","-cp",jar,"-d",classes,*sorted((root/"src").glob("*.java")))
    run("jar","cf",work/"classes.jar","-C",classes,".")
    run("java","-cp",tools/"lib"/"d8.jar","com.android.tools.r8.D8","--lib",jar,"--min-api","24",
        "--output",work,work/"classes.jar")
    with ZipFile(work/"base.apk","a") as z:
        z.write(work/"classes.dex","classes.dex")
    run(tools/"zipalign","-f","-p","4",work/"base.apk",work/"aligned.apk")
    if not key.exists():
        key=out/"routepad-debug.keystore"
        if not key.exists():
            run("keytool","-genkeypair","-keystore",key,"-alias","androiddebugkey",
                "-storepass","android","-keypass","android","-keyalg","RSA","-validity","3650","-dname","CN=Android Debug")
    signer=tools/"lib"/"apksigner.jar"
    run("java","-jar",signer,"sign","--ks",key,"--ks-key-alias","androiddebugkey","--ks-pass","pass:android",
        "--key-pass","pass:android","--out",apk,work/"aligned.apk")
    run("java","-jar",signer,"verify","--verbose",apk)
    print(apk, sha256(apk.read_bytes()).hexdigest())
