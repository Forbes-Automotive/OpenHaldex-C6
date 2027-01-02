# PlatformIO extra script (pre): build the LittleFS image from a gzipped copy
# of data/ instead of data/ itself.
#
# ESPAsyncWebServer serves "<file>.gz" with Content-Encoding: gzip whenever
# "<file>" is missing (both serveStatic and beginResponse(fs, path)), so the
# web UI works unchanged while taking far less flash and Wi-Fi airtime. The
# files are compressed byte-for-byte - no minifying, so nothing in the
# JavaScript can break - and data/ itself is never touched.
#
# version.json stays plain: the firmware reads it directly (readFsVersion).
# The guided update flashes the web UI BEFORE the firmware, and firmware V11.00.2
# and older refuses (and wipes) a web UI without files named exactly "index.html"
# and "app.js". So (V12.00.12):
#   index.html  stays plain
#   app.js      goes in packed, under the name main.js.gz, and the packed index.html
#               asks for main.js. A few bytes of plain app.js stay behind, only so
#               the old firmware finds the name. Saves ~200 KB.
# data/ keeps app.js as the real script: edit that one, never main.js.
import gzip
import os
import shutil

Import("env")  # noqa: F821  (provided by PlatformIO/SCons)

COMPRESS = (".html", ".js", ".css", ".json", ".svg", ".webmanifest", ".txt")
KEEP_PLAIN = {"version.json", "index.html"}  # files the firmware (old or new) looks for by name
MAIN_JS = "main.js"  # what app.js is called inside the image
APP_JS_STUB = b"// The page's script is main.js. This file stays so old firmware accepts the update.\n"
FS_BLOCKS = 0x70000 // 4096  # the web storage (src/partitions_4mb.csv)

src = env.subst("$PROJECT_DATA_DIR")  # noqa: F821
out = os.path.join(env.subst("$BUILD_DIR"), "data_gz")  # noqa: F821

if os.path.isdir(src):
    shutil.rmtree(out, ignore_errors=True)
    before = after = 0
    for root, _dirs, files in os.walk(src):
        rel = os.path.relpath(root, src)
        dest_dir = os.path.normpath(os.path.join(out, rel))
        os.makedirs(dest_dir, exist_ok=True)
        for name in files:
            path = os.path.join(root, name)
            data = open(path, "rb").read()
            before += len(data)
            if rel == "." and name == "app.js":
                open(os.path.join(dest_dir, name), "wb").write(APP_JS_STUB)
                name = MAIN_JS  # packed below, as main.js.gz
            elif rel == "." and name == "index.html":
                if data.count(b'src="./app.js') != 1:
                    raise SystemExit("gzip_webui: index.html must load ./app.js exactly once")
                data = data.replace(b'src="./app.js', b'src="./' + MAIN_JS.encode())
            if name.lower().endswith(COMPRESS) and name not in KEEP_PLAIN:
                # mtime=0 keeps the image reproducible from the same sources
                packed = gzip.compress(data, compresslevel=9, mtime=0)
                open(os.path.join(dest_dir, name + ".gz"), "wb").write(packed)
                after += len(packed)
            else:
                open(os.path.join(dest_dir, name), "wb").write(data)
                after += len(data)
    env.Replace(PROJECT_DATA_DIR=out)  # noqa: F821
    print("gzip_webui: web UI %d -> %d bytes (%s)" % (before, after, out))
    # whole 4 KB blocks, plus 4 for the file system itself (very small files take less, so this reads high)
    blocks = 4 + sum(-(-os.path.getsize(os.path.join(r, f)) // 4096) for r, _d, fs in os.walk(out) for f in fs)
    print("gzip_webui: about %d of %d blocks, %d KB free" % (blocks, FS_BLOCKS, (FS_BLOCKS - blocks) * 4))
