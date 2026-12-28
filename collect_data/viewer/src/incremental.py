"""Plan additive, revision-pinned LeRobot uploads without remote deletions."""
import hashlib
import json
from pathlib import Path


def fingerprint(path, lfs):
    # Hugging Face returns Git blob IDs for regular files and SHA-256 for LFS.
    digest = hashlib.sha256() if lfs else hashlib.sha1(usedforsecurity=False)
    if not lfs:
        digest.update(f"blob {path.stat().st_size}\0".encode())
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def remote_files(api, repo, prefix, revision):
    from huggingface_hub.errors import EntryNotFoundError
    try:
        entries = api.list_repo_tree(repo, prefix, repo_type="dataset", revision=revision, recursive=True)
        return {entry.path: entry for entry in entries if hasattr(entry, "blob_id")}
    except EntryNotFoundError:
        return {}


def check_metadata(api, repo, revision, prefix, source, changed):
    def previous(path):
        return Path(api.hf_hub_download(repo, prefix+"/"+path, repo_type="dataset", revision=revision))

    if not changed:
        return
    if "meta/info.json" not in changed:
        raise ValueError(f"Conflicting metadata in {prefix}. No changes sent.")
    before = json.loads(previous("meta/info.json").read_text())
    after = json.loads((source/"meta/info.json").read_text())
    totals = {"total_episodes", "total_frames", "total_tasks", "splits"}
    if (any(before[k] >= after[k] for k in ("total_episodes","total_frames"))
            or before["total_tasks"] > after["total_tasks"]
            or any(before.get(k) != after.get(k) for k in (before.keys() | after.keys()) - totals)
            or any(doc["splits"] != {"train": f"0:{doc['total_episodes']}"} for doc in (before,after))):
        raise ValueError(f"Remote dataset is not a compatible prefix of {prefix}. No changes sent.")
    if "meta/tasks.parquet" in changed:
        import pyarrow.parquet as pq
        old = pq.read_table(previous("meta/tasks.parquet"))
        new = pq.read_table(source/"meta/tasks.parquet")
        if not old.equals(new.slice(0, len(old))):
            raise ValueError(f"Existing task labels differ in {prefix}. No changes sent.")


def compare(api, repo, base, revision, plans):
    changes = []
    report = {"folders": {}, "bytes": 0}
    signature = hashlib.sha256(json.dumps([repo, base, revision]).encode())
    for name, folder, _ in plans:
        source = folder/"lerobot"
        prefix = f"{base}/{name}/lerobot"
        remote = remote_files(api, repo, prefix, revision)
        changed = set()
        counts = dict(new=0, updated=0, identical=0)
        for path in sorted(source.rglob("*")):
            relative = path.relative_to(source)
            if (not path.is_file() or relative.parts[0] == "images" or path.suffix == ".tmp"
                    or {".cache", "__pycache__"}.intersection(relative.parts)):
                continue
            key = relative.as_posix()
            target = prefix+"/"+key
            entry = remote.pop(target, None)
            lfs = entry is None or bool(entry.lfs)
            digest = fingerprint(path, lfs)
            signature.update(json.dumps([target,digest]).encode())
            if entry is None:
                counts["new"] += 1
            elif digest == (entry.lfs.sha256 if lfs else entry.blob_id):
                counts["identical"] += 1
                continue
            elif key in {"meta/info.json","meta/stats.json","meta/tasks.parquet"}:
                changed.add(key)
                counts["updated"] += 1
            else:
                raise ValueError(f"File differs: {target}. Upload blocked.")
            changes.append((target,path))
            report["bytes"] += path.stat().st_size
        if remote:
            raise ValueError(f"Remote-only file: {min(remote)}. Upload blocked.")
        check_metadata(api,repo,revision,prefix,source,changed)
        report["folders"][name] = counts
    report["approval"] = signature.hexdigest()
    return report, changes


def commit_changes(api, repo, revision, changes):
    from huggingface_hub import CommitOperationAdd
    if not changes:
        return None
    operations = [CommitOperationAdd(path_in_repo=target, path_or_fileobj=path)
                  for target,path in changes]
    return api.create_commit(repo_id=repo, repo_type="dataset", parent_commit=revision,
                             operations=operations, commit_message=f"Sync {len(changes)} LeRobot files")
