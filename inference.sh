#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

case ${1:-} in
    start|status|stop) ;;
    *) echo 'Usage: ./inference.sh start|status|stop' >&2; exit 2 ;;
esac
if [[ ! -x .venv/bin/python ]]; then
    echo 'Install the Lightning SDK in .venv as described in README.md.' >&2
    exit 1
fi

# Runs inside the L4 container. Keep SAM's Transformers separate from vLLM.
serve() {
    set -eu
    local token=$HF_TOKEN
    unset HF_TOKEN
    python3 -m vllm.entrypoints.openai.api_server \
        --model Qwen/Qwen3-VL-8B-Instruct-FP8 --port 8001 --max-model-len 4096 \
        --max-num-seqs 1 --limit-mm-per-prompt '{"image":1,"video":0}' --skip-mm-profiling \
        --gpu-memory-utilization 0.60 --kv-cache-memory-bytes 805306368 --enforce-eager &
    python3 -m pip install -q --target /tmp/sam 'transformers==5.3.0' 'numpy<2.3' 'pillow<13'
    python3 -m pip install -q --no-deps --target /tmp/sam mistral-common==1.9.1
    printf '%s\n' "$SAM_SERVER" > /tmp/sam/sam3_server.py
    HF_TOKEN="$token" PYTHONPATH=/tmp/sam python3 -m uvicorn sam3_server:app --host 0.0.0.0 --port 8000 &
    wait -n
}

export START="$(declare -f serve); serve"
exec .venv/bin/python - "$1" <<'PY'
import os
import secrets
import shlex
import signal
import sys
import time
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from lightning_sdk.deployment import Deployment, Env, HttpHealthCheck, Secret, TokenAuth

name = 'carton-inference'
action = sys.argv[1]
config = Path('.env')
settings = {}
if config.exists():
    for line in config.read_text().splitlines():
        key, _, value = line.removeprefix('export ').partition('=')
        settings[key] = value
team = os.getenv('LIGHTNING_TEAMSPACE') or settings.get('LIGHTNING_TEAMSPACE')
if not team:
    sys.exit('Set LIGHTNING_TEAMSPACE to your Lightning teamspace')
if settings.get('LIGHTNING_TEAMSPACE', team) != team:
    sys.exit('This .env belongs to a different teamspace')
deployment = next((d for d in Deployment.list(teamspace=team) if d.name == name), None)
if deployment and not any(e.name == 'SAM_SERVER' for e in deployment.env):
    sys.exit('The deployment name is already in use')
if action == 'status':
    if deployment:
        print(name, deployment.current_state, 'ready replicas:', deployment.status.ready_replicas)
    else:
        print('No deployment yet')
    sys.exit()
if action == 'stop':
    if deployment:
        deployment.stop()
    print('Stopped')
    sys.exit()

signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
server = Path('src/depalletize_control/sam3_server.py').read_text()
env = [Secret('HF_TOKEN'), Env('START', os.environ['START']), Env('SAM_SERVER', server)]
started = False
try:
    if not config.exists():
        if deployment:
            sys.exit('Restore the .env created for this deployment before starting it')
        token = secrets.token_urlsafe(32)
        with config.open('x') as f:
            os.fchmod(f.fileno(), 0o600)
            f.write(f'export LIGHTNING_TEAMSPACE={shlex.quote(team)}\nexport SAM3_TOKEN={token}\nexport QWEN_TOKEN={token}\n')
    else:
        token = settings.get('SAM3_TOKEN')
        if not token or token != settings.get('QWEN_TOKEN') or set(settings) - {
                'SAM3_TOKEN', 'QWEN_TOKEN', 'LIGHTNING_TEAMSPACE', 'SAM3_URL', 'QWEN_URL'}:
            sys.exit('Refusing to overwrite an existing .env. Move it aside before setup.')
    if not deployment:
        print('Creating one L4 replica', flush=True)
        deployment = Deployment.create(name, teamspace=team, machine='L4', ports=['8000', '8001'],
            image='vllm/vllm-openai:v0.11.2', entrypoint='python3',
            command='''-c "import os; os.execl('/bin/bash', 'bash', '-ec', os.environ['START'])"''',
            env=env,
            auth=TokenAuth(token), include_credentials=False, health_check=HttpHealthCheck('/health', 8000))
        started = True
    elif str(deployment.current_state) == 'DEPLOYMENT_STATE_STOPPED':
        deployed = {e.name: e.value for e in deployment.env}
        if deployed.get('START') != os.environ['START'] or deployed.get('SAM_SERVER') != server:
            deployment.update(env=env)
        started = True
        deployment.start()

    deadline = time.monotonic() + 900
    while time.monotonic() < deadline:
        deployment.refresh()
        status = deployment.status
        if status.failing_replicas and not status.pending_replicas and not status.ready_replicas:
            sys.exit('Replica failed to start')
        if status.ready_replicas:
            sam, qwen = status.urls
            try:
                for url in (sam + '/health', qwen + '/v1/models'):
                    with urlopen(Request(url, headers={'Authorization': 'Bearer ' + token}), timeout=10):
                        pass
            except HTTPError as error:
                if error.code < 500:
                    raise
            except TimeoutError:
                pass
            else:
                config.write_text(f'export LIGHTNING_TEAMSPACE={shlex.quote(team)}\n'
                                  f'export SAM3_TOKEN={shlex.quote(token)}\nexport QWEN_TOKEN={shlex.quote(token)}\n'
                                  f'export SAM3_URL={shlex.quote(sam)}\nexport QWEN_URL={shlex.quote(qwen)}\n')
                print('SAM 3 and Qwen ready. Run: source .env')
                break
        print('Waiting for SAM 3 and Qwen...', flush=True)
        time.sleep(15)
    else:
        sys.exit('Startup timed out')
except BaseException:
    if started:
        deployment.stop()
    raise
PY
