# Source this file: source env.sh
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"

_sdk_ok() {
    [[ -x "$1/bin/arm-vita-eabi-gcc" ]]
}

if _sdk_ok "${VITASDK:-}"; then
    :
elif _sdk_ok "$PROJECT_DIR/.vitasdk"; then
    VITASDK="$PROJECT_DIR/.vitasdk"
else
    VITASDK=""
    for candidate in "${HOME:-}/vitasdk" /usr/local/vitasdk /opt/vitasdk; do
        if _sdk_ok "$candidate"; then
            VITASDK="$candidate"
            break
        fi
    done

    if [[ -z "$VITASDK" ]]; then
        compiler="$(command -v arm-vita-eabi-gcc || true)"
        if [[ -n "$compiler" ]]; then
            candidate="$(cd "$(dirname "$compiler")/.." && pwd -P)"
            if _sdk_ok "$candidate"; then
                VITASDK="$candidate"
            fi
        fi
    fi
fi

if ! _sdk_ok "${VITASDK:-}"; then
    echo "VitaSDK not found. Set VITASDK to its install directory, then source env.sh." >&2
    return 1 2>/dev/null || exit 1
fi

export VITASDK
export PATH="$VITASDK/bin:$PATH"
export CC="$VITASDK/bin/arm-vita-eabi-gcc"
export CXX="$VITASDK/bin/arm-vita-eabi-g++"

echo "VitaSDK=$VITASDK"
echo "GCC=$CC"