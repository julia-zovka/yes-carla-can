#!/bin/bash

CARLA_FOLDER_NAME="${CARLA_FOLDER_NAME:-carla-0-9-15}"
CONDA_ENV_NAME="${CONDA_ENV_NAME:-n4s_env}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DBC_PATH="${DBC_PATH:-data/carla.dbc}"
VCAN_INTERFACE="${VCAN_INTERFACE:-vcan0}"
MAP="${MAP:-}"
AVTP_DIR="${SCRIPT_DIR}/avtp_network"
LOGS_DIR="${SCRIPT_DIR}/traffic_logs"

CAM_AUTOPILOT_IFACE="veth-a"
CORRUPTED_NODE_RX="veth-s-cn"
CORRUPTED_NODE_TX="veth-cn"

WITH_AVTP=0   # --avtp liga a rede AVTP/Ethernet (setup.sh, corrupted_node, camera_autopilot)

usage() {
    cat <<EOF
Usage: $0 [-h|--help] [--dbc <path>] [--vcan <name>] [--map <name>] [--avtp]

Start the "Yes, CARLA CAN" simulation environment.

What this script does:
  1. Launches the CARLA simulator in headless, low-quality mode
  2. Creates the virtual AVTP network (namespaces, veths, bridge) and the
     in-line corrupted_node — if --avtp is given
  3. Creates the virtual CAN bus (${VCAN_INTERFACE:-vcan0}) using the Linux kernel vcan module
  4. Creates a second virtual CAN bus (vcan1) for the attacker and bridges them via can-gw
     so that candump labels attacker frames as 'R' and normal frames as 'T'
  5. Waits for CARLA to initialise
  6. Starts the CARLA client module (spawns the vehicle and sensors)
  7. Starts the vehicle controls module (translates vehicle state into CAN frames)
  8. Starts the corrupted_node and the camera-based autopilot — if --avtp is given

Every run writes its logs to traffic_logs/run_<YYYY-mm-dd_HHMMSS>/:
  can.log        candump of the main CAN bus (always)
  avtp.pcap      AVTP frames captured on the virtual switch (--avtp only)
  tcpdump.log    tcpdump messages (--avtp only)

Options:
  -h, --help      Show this help message and exit
  --dbc <path>    Path to the DBC file defining the virtual CAN network schema
                  (default: data/carla.dbc)
  --vcan <name>   Name of the virtual CAN interface to create (default: vcan0)
  --map <name>    CARLA map to load in the client (e.g. Town01, Town10HD).
                  If omitted, the client uses the map currently loaded by CARLA.
  --avtp          Enable the AVTP/Ethernet side: run avtp_network/setup.sh,
                  start corrupted_node and camera_autopilot. CARLA, the vcan bus
                  and the vehicle controls module still come up normally.
                  AVTP_ENABLED=0 is exported for CARLA_client_module.py, so
                  sensors/camera.py's RGBCameraSensor skips opening veth-s
                  and the MPEG-TS/AVTP encoder — it just shows the camera
                  locally in Pygame, no crash.

Environment variables:
  CARLA_FOLDER_NAME     Directory where CARLA is installed (default: carla-0-9-15)
  CONDA_ENV_NAME        Conda environment to use (default: n4s_env)
  DBC_PATH              DBC file path, overridden by --dbc if provided
  VCAN_INTERFACE        Virtual CAN interface name, overridden by --vcan if provided (default: vcan0)
  MAP                   CARLA map name, overridden by --map if provided
  VK_ICD_FILENAMES      Force a specific Vulkan ICD file (skips auto-detection)
EOF
}

# Allow overriding the DBC file via --dbc argument
while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --dbc) DBC_PATH="$2"; shift 2 ;;
        --vcan) VCAN_INTERFACE="$2"; shift 2 ;;
        --map) MAP="$2"; shift 2 ;;
        --avtp) WITH_AVTP=1; shift ;;
        *) echo "Unknown argument: $1"; usage; exit 1 ;;
    esac
done

# Exporta o diretório do projeto para o PYTHONPATH (preservado pelo sudo -E)---- para evitar problemas com importaco de modulos
export PYTHONPATH="${SCRIPT_DIR}:${PYTHONPATH:-}"

# Desativa o backend de áudio do SDL (usado pelo pygame no CARLA_client_module.py).
# O cliente só usa pygame para exibir a janela/câmera, nunca toca som — mas
# pygame.init() tenta abrir um dispositivo de áudio por padrão. Rodando como
# root (sudo), isso falha ao tentar falar com o PulseAudio do usuário normal
# (erro de XDG_RUNTIME_DIR) e cai para ALSA, que por sua vez gera warnings de
# "underrun" repetidos. SDL_AUDIODRIVER=dummy evita que o SDL sequer tente
# abrir um dispositivo de áudio real, eliminando os dois avisos na raiz.
# Exportado aqui (preservado por "sudo -E") para cobrir todos os processos
# Python chamados abaixo.
export SDL_AUDIODRIVER=dummy

# Avisa o CARLA_client_module.py (e, por tabela, sensors/camera.py) se a
# rede AVTP está de pé ou não, via --avtp acima. RGBCameraSensor lê isso
# pra decidir se abre veth-s e manda o stream MPEG-TS/AVTP, ou se só exibe
# a câmera localmente no Pygame. Exportado aqui (preservado por "sudo -E").
export AVTP_ENABLED=$WITH_AVTP

# Resolve Conda Python binary dynamically (no hardcoded user paths)
if [[ -n "${CONDA_PREFIX}" && "${CONDA_DEFAULT_ENV}" == "${CONDA_ENV_NAME}" ]]; then
    PYTHON_EXEC="${CONDA_PREFIX}/bin/python"
else
    # Fallback search via conda environment list
    PYTHON_EXEC=$(conda env list 2>/dev/null | grep -E "^${CONDA_ENV_NAME}[[:space:]]" | awk '{print $NF"/bin/python"}')
fi

# Fallback to system python if Conda is not active or environment not found
if [[ -z "${PYTHON_EXEC}" || ! -f "${PYTHON_EXEC}" ]]; then
    PYTHON_EXEC=$(which python)
fi

echo "Using Python binary: ${PYTHON_EXEC}"



# On hybrid Intel/NVIDIA systems, Vulkan may default to the Intel GPU and cause
# crashes. Force the NVIDIA ICD if available; otherwise fall back to the default.
# Skip auto-detection if the user already set VK_ICD_FILENAMES explicitly.
if [[ -n "${VK_ICD_FILENAMES}" ]]; then
    echo "VK_ICD_FILENAMES already set to '${VK_ICD_FILENAMES}'. Skipping auto-detection."
else
    NVIDIA_ICD=$(find /usr/share/vulkan/icd.d /etc/vulkan/icd.d 2>/dev/null -name "nvidia_icd*.json" | head -1)
    if [[ -n "${NVIDIA_ICD}" ]]; then
        echo "NVIDIA Vulkan ICD detected (${NVIDIA_ICD}). Forcing VK_ICD_FILENAMES to use NVIDIA GPU."
        export VK_ICD_FILENAMES="${NVIDIA_ICD}"
    else
        echo "No NVIDIA Vulkan ICD found. Using system default GPU."
    fi
fi

# Start CARLA simulator in the background
echo "Starting CARLA simulator..."
# "< /dev/null": builds do Unreal Engine costumam ter uma thread de console
# que lê stdin pra aceitar comandos remotos, mesmo headless. Sem isso, em
# background, ele ficaria disputando a entrada do terminal.
./${CARLA_FOLDER_NAME}/CarlaUE4.sh -RenderOffScreen -quality-level=Low -nosound < /dev/null &

# Per-run log folder (CAN + AVTP logs of the same run live together)
RUN_DIR="${LOGS_DIR}/run_$(date +%Y-%m-%d_%H:%M:%S)"
mkdir -p "${RUN_DIR}"
echo "${RUN_DIR}" > "${LOGS_DIR}/.current_run"
echo "Logs for this run: ${RUN_DIR}"


if [[ $WITH_AVTP -eq 1 ]]; then
    echo "Setting up AVTP virtual network..."
    sudo bash "${AVTP_DIR}/setup.sh" --capture --capture-dir "${RUN_DIR}"

    # 3. Mover a ponta veth-s para o Host (permite ao CARLA rodar no Host com acesso ao AVTP L2)
    echo "Exposing AVTP sender interface to Host..."
    sudo ip netns exec sender ip link set veth-s netns 1
    sleep 1
    sudo ip link set dev veth-s up
else
    echo "--no-avtp: pulando a rede AVTP (setup.sh, corrupted_node, camera_autopilot)."
fi


echo "Setting up virtual CAN bus..."
sudo modprobe vcan
sudo modprobe can-gw
sudo ip link add dev "${VCAN_INTERFACE}" type vcan 2>/dev/null || true
sudo ip link set up "${VCAN_INTERFACE}" 2>/dev/null || true

# Set up attacker CAN bus and bridge it to the main bus via can-gw.
# Frames sent on vcan1 are forwarded to vcan0 and marked 'R' (received) by candump,
# while frames sent directly on vcan0 are marked 'T' (transmitted).
echo "Setting up attacker CAN bus and can-gw bridge..."
sudo ip link add dev vcan1 type vcan 2>/dev/null || true
sudo ip link set up vcan1 2>/dev/null || true
sudo cangw -A -s vcan1 -d "${VCAN_INTERFACE}" -e 2>/dev/null || true
sudo cangw -A -s "${VCAN_INTERFACE}" -d vcan1 -e 2>/dev/null || true

echo "Recording CAN traffic on ${VCAN_INTERFACE} -> ${RUN_DIR}/can.log"
candump -x "${VCAN_INTERFACE}" -f "${RUN_DIR}/can.log" &
echo $! > "${LOGS_DIR}/.candump.pid"




# Give CARLA a moment to initialise before connecting clients.
echo "Waiting for CARLA to start..."
CARLA_READY=false
for i in $(seq 1 60); do
    if (exec 3<>"/dev/tcp/127.0.0.1/2000") 2>/dev/null; then
        exec 3>&- 3<&-
        CARLA_READY=true
        break
    fi
    sleep 1
done
if [[ "${CARLA_READY}" == "true" ]]; then
    echo "  [i] CARLA respondendo na porta 2000 (demorou ~${i}s pra subir)."
else
    echo "  [!] CARLA não respondeu na porta 2000 depois de 60s — seguindo"
    echo "      mesmo assim, mas pode ser preciso investigar o log do CarlaUE4.sh."
fi
# Mesmo com a porta já respondendo, dá uma folga extra pro UE4 terminar
# qualquer inicialização de janela/input que ainda esteja em andamento.
sleep 3

# Executa os módulos Python no Host com privilégios para o Scapy
echo "Starting CARLA client module..."
CLIENT_ARGS=(--vcan "${VCAN_INTERFACE}")
if [[ -n "${MAP}" ]]; then
    echo "Requesting CARLA map: ${MAP}"
    CLIENT_ARGS+=(--map "${MAP}")
fi
if [[ "${WITH_AVTP}" -eq 1 ]]; then
    CLIENT_ARGS+=(--avtp)
fi

# Executar os módulos Python no Host com sudo -E (Acesso a vcan0 + veth-s Socket RAW + localhost)
echo ""
echo "======================================================================"
echo " INFRAESTRUTURA DE REDE E CARLA PRONTOS!"
if [[ $WITH_AVTP -eq 1 ]]; then
    echo " O corrupted_node sobe automaticamente logo abaixo, já com --display"
    echo " (em pass-through até você ligar o ataque com SIGUSR1)."
else
    echo " Sem --avtp: corrupted_node e camera_autopilot NÃO vão subir."
fi
echo "======================================================================"

if [[ $WITH_AVTP -eq 1 ]]; then
    # O corrupted_node sobe como root (sudo -E) e abre uma janela ffplay
    # (--display já está fixo na chamada abaixo) — sem isto, o X recusa a
    # conexão de um processo rodando como outro usuário. Silencioso e sem
    # travar o script se não houver ambiente gráfico (ex: rodando headless/SSH
    # sem X, ou comando xhost ausente): nesse caso o corrupted_node continua
    # funcionando normalmente, só a janela do ffplay é que nunca abre.
    if command -v xhost >/dev/null 2>&1 && [[ -n "${DISPLAY:-}" ]]; then
        xhost +local:sudo >/dev/null 2>&1 \
            && echo "  [i] xhost +local:sudo aplicado (janela do ffplay liberada para o root)." \
            || echo "  [!] 'xhost +local:sudo' falhou — a janela do ffplay pode não abrir."
    else
        echo "  [i] Sem DISPLAY/xhost disponível — seguindo sem liberar janela gráfica."
    fi
fi


if [[ $WITH_AVTP -eq 1 ]]; then
    # corrupted_node primeiro: ele é o ÚNICO caminho do sender até o switch,
    # então precisa estar de pé antes de a câmera começar a enviar. Sobe em
    # pass-through (sem --corrupt); ligue o ataque depois com: sudo kill -USR1 <pid>.
    echo "Starting corrupted_node (MITM em linha, pass-through até SIGUSR1)..."
    CORRUPTED_NODE_LOG="${SCRIPT_DIR}/avtp_network/logs/corrupted_node.log"
    echo "  [i] Log do corrupted_node em: ${CORRUPTED_NODE_LOG}"
    sudo -E "${PYTHON_EXEC}" -u "${SCRIPT_DIR}/avtp_network/corrupted_node.py" \
        -i "${CORRUPTED_NODE_RX}" -o "${CORRUPTED_NODE_TX}" --display --replay-capture\
        --corrupt-mode syncbyte \
        < /dev/null > "${CORRUPTED_NODE_LOG}" 2>&1 &
    echo "  [i] Para ligar/desligar o ataque: sudo kill -USR1 \$(pgrep -f corrupted_node.py)"
fi

# Executar os módulos Python no Host
echo "Starting CARLA client module..."
sudo -E "${PYTHON_EXEC}" "${SCRIPT_DIR}/CARLA_client_module.py" "${CLIENT_ARGS[@]}" &

echo "Starting vehicle controls module..."
sudo "${PYTHON_EXEC}" "${SCRIPT_DIR}/vehicle_controls_module.py" --dbc "${DBC_PATH}" --vcan "${VCAN_INTERFACE}" &

if [[ $WITH_AVTP -eq 1 ]]; then
    echo "Starting camera-based autopilot (desligado até a tecla 'K')..."
    CAM_AUTOPILOT_LOG="${SCRIPT_DIR}/avtp_network/logs/camera_autopilot.log"
    echo "  [i] Log do camera_autopilot em: ${CAM_AUTOPILOT_LOG}"
    sudo -E "${PYTHON_EXEC}" -u "${SCRIPT_DIR}/camera_autopilot.py" --show-debug \
        --interface "${CAM_AUTOPILOT_IFACE}" --dbc "${DBC_PATH}" --vcan "${VCAN_INTERFACE}" \
        < /dev/null > "${CAM_AUTOPILOT_LOG}" 2>&1 &
else
    echo "Skipping camera-based autopilot (--no-avtp)."
fi

echo "Environment is completely up!"
echo "Logs for this run: ${RUN_DIR}"