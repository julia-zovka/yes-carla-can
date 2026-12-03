#!/bin/bash
# =============================================================================
# setup.sh — Virtual AVTP Network: namespace + bridge setup
# =============================================================================
#
# Creates a minimal virtual Layer-2 network composed of three Linux network
# namespaces connected by a software bridge:
#
#   [sender]  veth-s ── veth-s-cn  [corrupted_node]  veth-cn ─┐
#   (raiz)                   (raiz, inline)             veth-cn-sw
#                                                            │
#                                                       br0 (switch ns)
#                                       veth-r-sw ── veth-r  [receiver ns]
#                                       veth-a-sw ── veth-a  [autopilot, raiz]
#
# corrupted_node.py fica EM LINHA entre o sender e o switch: o sender só
# alcança o br0 através dele. veth-a (autopilot) e as veths do nó ficam na
# raiz de propósito: autopilot e nó precisam de vcan0 / CARLA em 127.0.0.1.
#
# No IP addresses are configured. AVTP operates at Ethernet (Layer 2) only.
#
# Usage:
#   sudo bash setup.sh              # bring up the virtual network
#   sudo bash setup.sh --capture    # bring up + start tcpdump on br0
#   sudo bash setup.sh --capture --capture-dir <dir>   # write capture files into <dir>
#   sudo bash setup.sh --teardown   # destroy all namespaces / interfaces
#
# With --capture, all AVTP frames crossing the bridge are written to a
#timestamped .pcap file in the current directory.  With --capture-dir <dir>,
# they are written to <dir>/avtp.pcap (tcpdump output in <dir>/tcpdump.log).
# The capture runs until --teardown is called or the process is killed manually.
#
# timestamped .pcap file in the current directory.  The capture runs until
# --teardown is called or the process is killed manually.
#
# After setup, run each script inside its respective namespace, e.g.:
#   sudo ip netns exec receiver python3 receiver.py
#   sudo ip netns exec sender   python3 sender.py
#
# =============================================================================
set -euo pipefail

NS_SENDER="sender"
NS_SWITCH="switch"
NS_RECEIVER="receiver"
AUTOPILOT_IF="veth-a"          # ponta do autopilot (namespace raiz)
AUTOPILOT_IF_SW="veth-a-sw"    # ponta no switch, presa ao br0
# corrupted_node.py fica EM LINHA entre o sender e o switch (namespace raiz):
#   sender(veth-s) -> CN_RX(veth-s-cn) -> [corrompe?] -> CN_TX(veth-cn) -> CN_TX_SW(br0)
# Só CN_TX_SW entra no switch/br0; CN_RX e CN_TX ficam na raiz, FORA do br0,
# pra que o único caminho do sender até o switch passe por dentro do nó.
CN_RX="veth-s-cn"              # lê o sender (raiz)
CN_TX="veth-cn"                # escreve no switch (raiz)
CN_TX_SW="veth-cn-sw"          # ponta no switch, presa ao br0

# ── Argument parsing ──────────────────────────────────────────────────────────
TEARDOWN=0
CAPTURE=0
CAPTURE_DIR=""
while [[ $# -gt 0 ]]; do
    case $1 in
        --teardown)    TEARDOWN=1; shift ;;
        --capture)     CAPTURE=1;  shift ;;
        --capture-dir) CAPTURE_DIR="$2"; shift 2 ;;
        *)
            echo "Unknown argument: $1"
            echo "Usage: $0 [--capture [--capture-dir <dir>]] [--teardown]"
            exit 1
            ;;
    esac
done

TCPDUMP_PID_FILE="/tmp/avtp_tcpdump.pid"

# ── Teardown ──────────────────────────────────────────────────────────────────
teardown() {
    echo "[*] Tearing down virtual AVTP network..."

    # Stop any running tcpdump capture.
    # tcpdump drops privileges to the 'tcpdump' user after opening the socket,
    # so a direct kill may be refused; deleting the namespace below will
    # terminate the process regardless.
    if [[ -f "$TCPDUMP_PID_FILE" ]]; then
        TDPID=$(cat "$TCPDUMP_PID_FILE")
        if kill -0 "$TDPID" 2>/dev/null; then
            kill "$TDPID" 2>/dev/null && echo "    stopped tcpdump (PID $TDPID)" || \
                echo "    tcpdump (PID $TDPID) will be stopped by namespace removal"
        fi
        rm -f "$TCPDUMP_PID_FILE"
    fi

    ip netns del "$NS_SENDER"   2>/dev/null && echo "    deleted namespace: $NS_SENDER"   || true
    ip netns del "$NS_SWITCH"   2>/dev/null && echo "    deleted namespace: $NS_SWITCH"   || true
    ip netns del "$NS_RECEIVER" 2>/dev/null && echo "    deleted namespace: $NS_RECEIVER" || true
    # veth-a normalmente some junto com o namespace do switch (a outra
    # ponta do par é destruída lá); isto só cobre sobras de um setup parcial.
    ip link del "$AUTOPILOT_IF" 2>/dev/null && echo "    deleted interface: $AUTOPILOT_IF" || true
    # CN_RX<->veth-s e CN_TX<->CN_TX_SW: veth-s e CN_RX ficam na raiz (não
    # somem com nenhum namespace), então removem-se à mão. Apagar uma ponta
    # apaga o par.
    ip link del "$CN_RX" 2>/dev/null && echo "    deleted interface: $CN_RX" || true
    ip link del "$CN_TX" 2>/dev/null && echo "    deleted interface: $CN_TX" || true
    ip link del veth-s   2>/dev/null || true
    echo "[+] Teardown complete."
}

if [[ $TEARDOWN -eq 1 ]]; then
    teardown
    exit 0
fi

# ── Clean any leftover state ──────────────────────────────────────────────────
echo "[*] Cleaning up any previous namespaces..."
ip netns del "$NS_SENDER"   2>/dev/null || true
ip netns del "$NS_SWITCH"   2>/dev/null || true
ip netns del "$NS_RECEIVER" 2>/dev/null || true
ip link del "$AUTOPILOT_IF"  2>/dev/null || true
ip link del "$CN_RX"         2>/dev/null || true
ip link del "$CN_TX"         2>/dev/null || true
ip link del veth-s           2>/dev/null || true

# ── Create namespaces ─────────────────────────────────────────────────────────
echo "[*] Creating namespaces: $NS_SENDER, $NS_SWITCH, $NS_RECEIVER"
ip netns add "$NS_SENDER"
ip netns add "$NS_SWITCH"
ip netns add "$NS_RECEIVER"

# ── Create veth pairs ─────────────────────────────────────────────────────────
#   veth-s      <-> veth-s-cn    (sender -> corrupted_node, NÃO toca o br0)
#   veth-cn     <-> veth-cn-sw   (corrupted_node -> switch/br0)
#   veth-r      <-> veth-r-sw    (receiver side)
#   veth-a      <-> veth-a-sw    (camera autopilot side)
echo "[*] Creating virtual Ethernet pairs..."
ip link add veth-s    type veth peer name "$CN_RX"
ip link add "$CN_TX"  type veth peer name "$CN_TX_SW"
ip link add veth-r    type veth peer name veth-r-sw
ip link add "$AUTOPILOT_IF" type veth peer name "$AUTOPILOT_IF_SW"

# ── Assign interfaces to namespaces ──────────────────────────────────────────
echo "[*] Moving interfaces into namespaces..."
ip link set veth-s    netns "$NS_SENDER"            # 1_up move pro host
ip link set veth-r    netns "$NS_RECEIVER"
ip link set veth-r-sw netns "$NS_SWITCH"
ip link set "$CN_TX_SW"        netns "$NS_SWITCH"   # só a saída do nó entra no br0
ip link set "$AUTOPILOT_IF_SW" netns "$NS_SWITCH"   # veth-a fica onde está (raiz)
# CN_RX (veth-s-cn) e CN_TX (veth-cn) ficam na raiz, junto do nó.

# ── Bring up loopbacks ────────────────────────────────────────────────────────
ip -n "$NS_SENDER"   link set lo up
ip -n "$NS_SWITCH"   link set lo up
ip -n "$NS_RECEIVER" link set lo up

# ── Bring up veth endpoints ───────────────────────────────────────────────────
echo "[*] Bringing up interfaces..."
ip -n "$NS_SENDER"   link set veth-s    up
ip -n "$NS_RECEIVER" link set veth-r    up
ip -n "$NS_SWITCH"   link set veth-r-sw up
ip -n "$NS_SWITCH"   link set "$CN_TX_SW"        up
ip -n "$NS_SWITCH"   link set "$AUTOPILOT_IF_SW" up
# Rede é só L2: sem IPv6 nas veths da raiz, pra o host não soltar
# router solicitation/MLD dentro do switch.
for IF in "$AUTOPILOT_IF" "$CN_RX" "$CN_TX"; do
    sysctl -q -w "net.ipv6.conf.${IF}.disable_ipv6=1" 2>/dev/null || true
    ip link set "$IF" up
done

# ── Create bridge in switch namespace ────────────────────────────────────────
echo "[*] Creating bridge br0 in $NS_SWITCH..."
ip -n "$NS_SWITCH" link add br0 type bridge
ip -n "$NS_SWITCH" link set br0 up

# Attach veth interfaces to the bridge
ip -n "$NS_SWITCH" link set "$CN_TX_SW" master br0   # entrada do nó atacante no br0
ip -n "$NS_SWITCH" link set veth-r-sw master br0
ip -n "$NS_SWITCH" link set "$AUTOPILOT_IF_SW" master br0

# Disable STP — we don't need spanning tree in this simple topology
ip -n "$NS_SWITCH" link set br0 type bridge stp_state 0

# ── Optional packet capture ───────────────────────────────────────────────────
CAP_FILE=""
if [[ $CAPTURE -eq 1 ]]; then
    if [[ -n "$CAPTURE_DIR" ]]; then
        mkdir -p "$CAPTURE_DIR"
        CAP_FILE="$(cd "$CAPTURE_DIR" && pwd)/avtp.pcap"
        TCPDUMP_LOG="$(dirname "$CAP_FILE")/tcpdump.log"
    else
        CAP_FILE="$(pwd)/avtp_capture_$(date +"%Y-%m-%d_%H:%M:%S").pcap"
        TCPDUMP_LOG="/tmp/avtp_tcpdump.log"
    fi
    echo "[*] Starting packet capture → $CAP_FILE"
    # -Z root: keep root privileges so tcpdump can write into user-owned folders
    ip netns exec "$NS_SWITCH" \
        tcpdump -Z root -i br0 -w "$CAP_FILE" ether proto 0x22F0 \
        > "$TCPDUMP_LOG" 2>&1 &
    echo $! > "$TCPDUMP_PID_FILE"
    echo "    tcpdump PID: $(cat $TCPDUMP_PID_FILE)"
fi
