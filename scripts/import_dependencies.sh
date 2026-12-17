#!/usr/bin/env bash
set -euo pipefail

PRODUCT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
DEPENDENCY_SOURCE="${AUTORACER_DEPENDENCY_SOURCE:-}"
FULL_PACKAGE_MANIFEST="${PRODUCT_ROOT}/dependencies/vendor-packages.tsv"
FULL_REPOSITORY_MANIFEST="${PRODUCT_ROOT}/dependencies/autoracer.repos"
RC_PACKAGE_MANIFEST="${PRODUCT_ROOT}/dependencies/vendor-packages-rc.tsv"
RC_REPOSITORY_MANIFEST="${PRODUCT_ROOT}/dependencies/autoracer-rc.repos"
FULL_VERSION_LOCK="${PRODUCT_ROOT}/dependencies/versions.lock.yaml"
RC_VERSION_LOCK="${PRODUCT_ROOT}/dependencies/versions-rc.lock.yaml"
VERSION_LOCK="${FULL_VERSION_LOCK}"

mode="reuse"
profile="full"
case "${1:-}" in
  "") ;;
  --reuse-rc) profile="rc" ;;
  --refresh) mode="local" ;;
  --refresh-rc) mode="local"; profile="rc" ;;
  --network) mode="network" ;;
  --verify-only) mode="verify" ;;
  --network-rc) mode="network"; profile="rc" ;;
  --verify-only-rc) mode="verify"; profile="rc" ;;
  *)
    echo "Usage: $0 [--reuse-rc|--refresh|--refresh-rc|--network|--verify-only|--network-rc|--verify-only-rc]" >&2
    exit 2
    ;;
esac

# shellcheck source=scripts/lib/workspace.bash
source "$PRODUCT_ROOT/scripts/lib/workspace.bash"
autoracer_select_workspace "$PRODUCT_ROOT" "$profile"
VENDOR_WS="$AUTORACER_VENDOR_WS"
PATCH_STACK_STAMP="${VENDOR_WS}/.autoracer_dependency_patch_stack.sha256"
PACKAGE_MANIFEST="${FULL_PACKAGE_MANIFEST}"
REPOSITORY_MANIFEST="${FULL_REPOSITORY_MANIFEST}"
if [[ "${profile}" == "rc" ]]; then
  PACKAGE_MANIFEST="${RC_PACKAGE_MANIFEST}"
  REPOSITORY_MANIFEST="${RC_REPOSITORY_MANIFEST}"
  VERSION_LOCK="${RC_VERSION_LOCK}"
fi

for required_manifest in "${PACKAGE_MANIFEST}" "${REPOSITORY_MANIFEST}" "${VERSION_LOCK}"; do
  if [[ ! -s "${required_manifest}" ]]; then
    echo "Missing dependency manifest: ${required_manifest}" >&2
    exit 1
  fi
done

copy_curated_packages() {
  local source_root="$1"
  local destination_workspace="$2"
  local package relative_path source_dir destination_dir

  while IFS=$'\t' read -r package relative_path; do
    [[ -n "${package}" && -n "${relative_path}" ]] || continue
    source_dir="${source_root}/${relative_path}"
    destination_dir="${destination_workspace}/src/${relative_path}"
    if [[ ! -f "${source_dir}/package.xml" ]]; then
      echo "Missing ${package} in dependency source: ${source_dir}" >&2
      exit 1
    fi
    mkdir -p "$(dirname "${destination_dir}")"
    rsync -a --delete \
      --exclude='.git' \
      --exclude='build' \
      --exclude='install' \
      --exclude='log' \
      --exclude='COLCON_IGNORE' \
      --exclude='*.db3' \
      "${source_dir}/" "${destination_dir}/"
  done < "${PACKAGE_MANIFEST}"
}

apply_patch_once() {
  local patch_file="$1"
  local target_workspace="$2"
  if patch --batch --forward --dry-run --silent -d "${target_workspace}" -p1 \
    < "${patch_file}" >/dev/null 2>&1
  then
    patch --batch --forward --silent -d "${target_workspace}" -p1 < "${patch_file}"
  elif patch --batch --reverse --forward --dry-run --silent \
    -d "${target_workspace}" -p1 \
    < "${patch_file}" >/dev/null 2>&1
  then
    printf 'already applied: %s\n' "$(basename "${patch_file}")"
  else
    echo "Patch does not apply cleanly: ${patch_file}" >&2
    exit 1
  fi
}

patch_stack_already_applied() {
  local target_workspace="$1"
  shift
  local snapshot relative_path patch_file index
  local -a patch_files=("$@")
  local -a touched_paths

  snapshot="$(mktemp -d)"
  mapfile -t touched_paths < <(
    sed -nE \
      's#^(\+\+\+ b/|--- a/)([^[:space:]]+).*$#\2#p' \
      "${patch_files[@]}" | sort -u
  )
  for relative_path in "${touched_paths[@]}"; do
    if [[ ! -e "${target_workspace}/${relative_path}" ]]; then
      rm -rf "${snapshot}"
      return 1
    fi
    mkdir -p "${snapshot}/$(dirname "${relative_path}")"
    cp -a "${target_workspace}/${relative_path}" "${snapshot}/${relative_path}"
  done

  for ((index = ${#patch_files[@]} - 1; index >= 0; --index)); do
    patch_file="${patch_files[index]}"
    if ! patch --batch --reverse --forward --silent -d "${snapshot}" -p1 \
      < "${patch_file}" >/dev/null 2>&1
    then
      rm -rf "${snapshot}"
      return 1
    fi
  done
  rm -rf "${snapshot}"
  return 0
}

patch_stack_matches_clean_reconstruction() {
  local target_workspace="$1"
  shift
  local snapshot relative_path patch_file source_path
  local -a patch_files=("$@")
  local -a touched_paths

  if [[ -z "${DEPENDENCY_SOURCE}" || ! -d "${DEPENDENCY_SOURCE}/src" ]]; then
    return 1
  fi
  snapshot="$(mktemp -d)"
  mapfile -t touched_paths < <(
    sed -nE \
      's#^(\+\+\+ b/|--- a/)([^[:space:]]+).*$#\2#p' \
      "${patch_files[@]}" | sort -u
  )
  for relative_path in "${touched_paths[@]}"; do
    source_path="${DEPENDENCY_SOURCE}/${relative_path}"
    if [[ -e "${source_path}" ]]; then
      mkdir -p "${snapshot}/$(dirname "${relative_path}")"
      cp -a "${source_path}" "${snapshot}/${relative_path}"
    fi
  done
  for patch_file in "${patch_files[@]}"; do
    if ! patch --batch --forward --silent -d "${snapshot}" -p1 \
      < "${patch_file}" >/dev/null 2>&1
    then
      rm -rf "${snapshot}"
      return 1
    fi
  done
  for relative_path in "${touched_paths[@]}"; do
    if ! cmp --silent \
      "${snapshot}/${relative_path}" "${target_workspace}/${relative_path}"
    then
      rm -rf "${snapshot}"
      return 1
    fi
  done
  rm -rf "${snapshot}"
  return 0
}

patch_stack_fingerprint() {
  local patch_file
  for patch_file in "$@"; do
    sha256sum "${patch_file}" | cut -d' ' -f1
  done | sha256sum | cut -d' ' -f1
}

recorded_patch_stack_prefix_length() {
  local recorded_hash="$1"
  shift
  local -a patch_files=("$@")
  local count prefix_hash

  for ((count = ${#patch_files[@]} - 1; count >= 1; --count)); do
    prefix_hash="$(patch_stack_fingerprint "${patch_files[@]:0:count}")"
    if [[ "${recorded_hash}" == "${prefix_hash}" ]]; then
      printf '%s\n' "${count}"
      return 0
    fi
  done
  return 1
}

verify_package_set() {
  local target_workspace="$1"
  local expected actual missing extra
  expected="$(mktemp)"
  actual="$(mktemp)"
  missing="$(mktemp)"
  extra="$(mktemp)"
  cut -f1 "${PACKAGE_MANIFEST}" | sort -u > "${expected}"
  local -a paths=("$target_workspace/src")
  if [[ "$target_workspace" == "$VENDOR_WS" ]]; then
    python3 -B -S "$PRODUCT_ROOT/scripts/lib/vendor.py" "$profile"
    paths+=("$AUTORACER_COMMON_WS/src")
  fi
  colcon --log-base /dev/null list --base-paths "${paths[@]}" --names-only | sort > "${actual}"
  comm -23 "${expected}" "${actual}" > "${missing}"
  comm -13 "${expected}" "${actual}" > "${extra}"

  if [[ -s "${missing}" || -s "${extra}" ]]; then
    diff -u "${expected}" "${actual}" || true
    rm -f "${expected}" "${actual}" "${missing}" "${extra}"
    echo "Vendor package set differs from ${PACKAGE_MANIFEST}" >&2
    return 1
  else
    printf 'verified vendor package set: %s packages\n' "$(wc -l < "${actual}")"
  fi
  rm -f "${expected}" "${actual}" "${missing}" "${extra}"
}

staging_workspace=""
temporary_checkout=""
previous_source=""

cleanup() {
  if [[ -n "${previous_source}" && -d "${previous_source}/src" && ! -e "${VENDOR_WS}/src" ]]; then
    mv "${previous_source}/src" "${VENDOR_WS}/src"
  fi
  if [[ -n "${previous_source}" && -d "${previous_source}" ]]; then
    rm -rf -- "${previous_source}"
  fi
  if [[ -n "${staging_workspace}" && -d "${staging_workspace}" ]]; then
    rm -rf -- "${staging_workspace}"
  fi
  if [[ -n "${temporary_checkout}" && -d "${temporary_checkout}" ]]; then
    rm -rf -- "${temporary_checkout}"
  fi
}

trap cleanup EXIT

target_workspace="${VENDOR_WS}"
replace_source=false

if [[ "${mode}" == "local" || "${mode}" == "network" ]]; then
  if [[ -z "${VENDOR_WS}" || "${VENDOR_WS}" == "/" || "${VENDOR_WS}" == "${HOME}" ]]; then
    echo "Refusing unsafe vendor workspace path: ${VENDOR_WS}" >&2
    exit 1
  fi
  mkdir -p "${VENDOR_WS}"
  staging_workspace="$(mktemp -d "${VENDOR_WS}/.import.XXXXXX")"
  mkdir -p "${staging_workspace}/src"
  target_workspace="${staging_workspace}"
  replace_source=true

  if [[ "${mode}" == "local" ]]; then
    if [[ -z "${DEPENDENCY_SOURCE}" || ! -d "${DEPENDENCY_SOURCE}/src" ]]; then
      echo "Set AUTORACER_DEPENDENCY_SOURCE to a dependency bundle containing src/" >&2
      exit 1
    fi
    copy_curated_packages "${DEPENDENCY_SOURCE}/src" "${target_workspace}"
  else
    command -v vcs >/dev/null || {
      echo "vcs is required for --network" >&2
      exit 1
    }
    temporary_checkout="$(mktemp -d)"
    mkdir -p "${temporary_checkout}/src"
    if [[ "${profile}" == "rc" ]]; then
      vcs import --shallow "${temporary_checkout}/src" < "${REPOSITORY_MANIFEST}"
    else
      vcs import "${temporary_checkout}/src" < "${REPOSITORY_MANIFEST}"
    fi
    copy_curated_packages "${temporary_checkout}/src" "${target_workspace}"
  fi
elif [[ ! -d "${VENDOR_WS}/src" ]]; then
  echo "Missing vendor workspace. Run $0 --refresh." >&2
  exit 1
fi

mapfile -t declared_patches < <(
  sed -nE \
    's#^[[:space:]]*-[[:space:]]+(dependencies/patches/[^[:space:]]+\.patch)[[:space:]]*$#\1#p' \
    "${VERSION_LOCK}"
)
if [[ "${#declared_patches[@]}" -eq 0 ]]; then
  echo "No dependency patches declared in ${VERSION_LOCK}" >&2
  exit 1
fi
declared_patch_files=()
for relative_patch in "${declared_patches[@]}"; do
  patch_file="${PRODUCT_ROOT}/${relative_patch}"
  if [[ ! -f "${patch_file}" ]]; then
    echo "Missing declared dependency patch: ${patch_file}" >&2
    exit 1
  fi
  declared_patch_files+=("${patch_file}")
done
patch_stack_hash="$(patch_stack_fingerprint "${declared_patch_files[@]}")"
recorded_patch_stack_hash=""
if [[ -f "${PATCH_STACK_STAMP}" ]]; then
  recorded_patch_stack_hash="$(<"${PATCH_STACK_STAMP}")"
fi

# Replay changed patch stacks on a private reconstruction, never on shared sources.
if [[ "$mode" != verify ]]; then
  exec 9>"$PRODUCT_ROOT/.workspace/vendor.lock"
  flock 9
fi
if [[ "$mode" == reuse && "$recorded_patch_stack_hash" != "$patch_stack_hash" ]]; then
  staging_workspace="$(mktemp -d "$VENDOR_WS/.import.XXXXXX")"
  target_workspace="$staging_workspace"
  cp -a "$AUTORACER_COMMON_WS/src" "$target_workspace/src"
  cp -a "$VENDOR_WS/src/." "$target_workspace/src/"
  replace_source=true
fi

if [[ "${mode}" == "verify" ]]; then
  if [[ "${recorded_patch_stack_hash}" != "${patch_stack_hash}" ]]; then
    echo "Vendor patch-stack stamp is missing or stale; refresh dependencies." >&2
    exit 1
  fi
  printf 'verified dependency patch-stack stamp: %s\n' "${patch_stack_hash}"
elif [[ "$mode" == local || "$mode" == network ]]; then
  if patch_stack_already_applied \
    "${target_workspace}" "${declared_patch_files[@]}"
  then
    for patch_file in "${declared_patch_files[@]}"; do
      printf 'already applied in local source: %s\n' "$(basename "${patch_file}")"
    done
  else
    for patch_file in "${declared_patch_files[@]}"; do
      apply_patch_once "${patch_file}" "${target_workspace}"
    done
  fi
elif [[ "${recorded_patch_stack_hash}" == "${patch_stack_hash}" ]]; then
  printf 'verified dependency patch-stack stamp: %s\n' "${patch_stack_hash}"
elif prefix_length="$(
  recorded_patch_stack_prefix_length \
    "${recorded_patch_stack_hash}" "${declared_patch_files[@]}"
)"; then
  remaining_patch_files=("${declared_patch_files[@]:prefix_length}")
  if patch_stack_already_applied \
    "${target_workspace}" "${remaining_patch_files[@]}"
  then
    for patch_file in "${remaining_patch_files[@]}"; do
      printf 'already applied in appended stack: %s\n' "$(basename "${patch_file}")"
    done
  else
    for patch_file in "${remaining_patch_files[@]}"; do
      apply_patch_once "${patch_file}" "${target_workspace}"
    done
  fi
  printf \
    'extended dependency patch-stack from %s to %s patches: %s\n' \
    "${prefix_length}" "${#declared_patch_files[@]}" "${patch_stack_hash}"
elif patch_stack_already_applied \
  "${target_workspace}" "${declared_patch_files[@]}"
then
  for patch_file in "${declared_patch_files[@]}"; do
    printf 'already applied in declared stack: %s\n' "$(basename "${patch_file}")"
  done
elif patch_stack_matches_clean_reconstruction \
  "${target_workspace}" "${declared_patch_files[@]}"
then
  for patch_file in "${declared_patch_files[@]}"; do
    printf 'verified against clean reconstruction: %s\n' "$(basename "${patch_file}")"
  done
else
  for patch_file in "${declared_patch_files[@]}"; do
    apply_patch_once "${patch_file}" "${target_workspace}"
  done
fi

verify_package_set "${target_workspace}"

if [[ "${replace_source}" == true ]]; then
  python3 -B -S "$PRODUCT_ROOT/scripts/lib/vendor.py" "$profile" --split-stage "$staging_workspace/src"
  previous_source="$(mktemp -d "${VENDOR_WS}/.previous.XXXXXX")"
  if [[ -d "${VENDOR_WS}/src" ]]; then
    mv "${VENDOR_WS}/src" "${previous_source}/src"
  fi
  mv "${staging_workspace}/src" "${VENDOR_WS}/src"
  rm -rf -- "${previous_source}"
  previous_source=""
  printf 'installed verified vendor source: %s\n' "${VENDOR_WS}/src"
fi

if [[ "${mode}" != "verify" ]]; then
  printf '%s\n' "${patch_stack_hash}" > "${PATCH_STACK_STAMP}"
  printf 'recorded dependency patch-stack stamp: %s\n' "${patch_stack_hash}"
fi
