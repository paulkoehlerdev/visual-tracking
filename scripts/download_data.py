#!/usr/bin/env python3
"""Download and extract the hackaTUM Task 1 dataset from the LRZ mirror."""

import fcntl
import ssl
import sys
import time
from http.client import HTTPException
from os import SEEK_END
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import BinaryIO
from urllib.request import Request, urlopen
from zipfile import BadZipFile, ZipFile, is_zipfile

# Direct file in the LRZ Sync+Share folder listed on page 16 of the challenge PDF.
URL = "https://syncandshare.lrz.de/dl/fiSGvSac9bbRFyxykjG1u7/dataset_extracted.zip"
ARCHIVE = Path(__file__).resolve().parents[1] / "data" / "dataset_extracted.zip"


def fetch(output: BinaryIO) -> None:
    offset = output.seek(0, SEEK_END)
    request = Request(URL)
    if offset:
        request.add_header("Range", f"bytes={offset}-")

    tls = ssl.create_default_context()
    system_bundle = Path("/etc/ssl/cert.pem")
    # Some macOS Python installations have no trust store configured.
    if sys.platform == "darwin" and not tls.get_ca_certs() and system_bundle.is_file():
        tls.load_verify_locations(cafile=system_bundle)

    with urlopen(request, timeout=60, context=tls) as response:
        length = int(response.headers.get("Content-Length", "0"))
        if length <= 0:
            raise OSError("The server did not report the archive size.")

        total = offset + length
        if response.status == 206:
            if response.headers.get("Content-Range") != f"bytes {offset}-{total - 1}/{total}":
                raise OSError("The server returned an unexpected byte range.")
        else:
            if response.headers.get_content_type() not in {
                "application/x-zip-compressed", "application/zip", "application/octet-stream"
            }:
                raise OSError("The server did not return a ZIP archive.")
            total = length
            output.seek(0)
            output.truncate(0)
            offset = 0

        print(f"Downloading {total / 1e9:.2f} GB from byte {offset:,}.", flush=True)
        last_update = time.monotonic()
        while chunk := response.read1(1024 * 1024):
            output.write(chunk)
            now = time.monotonic()
            if now - last_update >= 5:
                print(f"\r{output.tell() / total:.1%} downloaded", end="", flush=True)
                last_update = now
        if output.tell() != total:
            raise OSError("The transfer ended early. Rerun the script to resume.")
        print("\r100% downloaded. Checking the ZIP archive.", flush=True)


def download() -> None:
    if ARCHIVE.is_file():
        print(f"Already downloaded to {ARCHIVE}")
        return

    partial = ARCHIVE.with_suffix(".zip.part")
    with partial.open("a+b") as output:
        if not is_zipfile(output):
            fetch(output)
        with ZipFile(output) as archive:
            bad_file = archive.testzip()
            if bad_file is not None:
                raise BadZipFile(f"Corrupt ZIP entry {bad_file}. Delete {partial} and retry.")
        partial.replace(ARCHIVE)

    print(f"Downloaded to {ARCHIVE}")


def extract(destination: Path) -> None:
    print(f"Extracting to {destination}", flush=True)
    with TemporaryDirectory(prefix=f".{destination.name}-", dir=destination.parent) as staging:
        with ZipFile(ARCHIVE) as archive:
            archive.extractall(staging)
        (Path(staging) / destination.name).rename(destination)
    print(f"Extracted to {destination}")


def main() -> None:
    destination = ARCHIVE.with_suffix("")
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.with_suffix(".lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise OSError("Dataset setup is already running.") from error

        if destination.is_dir():
            print(f"Already extracted to {destination}")
            return

        download()
        extract(destination)


if __name__ == "__main__":
    try:
        main()
    except (BadZipFile, HTTPException, OSError, ValueError) as error:
        sys.exit(f"\nDataset setup failed: {error}")
    except KeyboardInterrupt:
        sys.exit("\nDataset setup interrupted. Rerun the script to continue.")
