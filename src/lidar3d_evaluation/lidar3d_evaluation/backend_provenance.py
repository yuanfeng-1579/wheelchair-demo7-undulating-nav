"""Reject a native library whose bytes differ from the recorded build."""
import json,hashlib
from pathlib import Path

def native_evidence(manifest_path):
 path=Path(manifest_path);m=json.loads(path.read_text());binary=Path(m['binary'])
 if hashlib.sha256(binary.read_bytes()).hexdigest()!=m['binary_sha256']:raise ValueError('native binary does not match build manifest')
 return m
