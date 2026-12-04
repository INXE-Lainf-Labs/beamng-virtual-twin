# Backend - BeamNG Virtual Twin

Servidor **FastAPI** que recebe a telemetria do veículo real (app Flutter), estima o estado
físico do veículo, constrói a trajetória de referência e fecha a malha de controle com o
veículo virtual executado no BeamNG.tech (via cliente BeamNGpy independente), registrando
tudo para avaliação da fidelidade do gêmeo digital.

A especificação de referência é o [`architecture-proposal.md`](../architecture-proposal.md)
(v2.0). A matriz de rastreabilidade requisito → código → teste está em
[`docs/CONFORMIDADE.md`](docs/CONFORMIDADE.md).

> A física do BeamNG.tech permanece ativa: o backend **só envia comandos de direção,
> acelerador e freio**. Ele nunca reposiciona nem reorienta o veículo virtual.

---

## 0. Perfil do projeto: HB20 + simulador do Inmetro

Os padrões da configuração seguem o veículo e o simulador do projeto (repositório
`INXE-Lainf-Labs/beamng`: cenário `inmetro`, `brenoveras_hb20_premium`,
`set_deterministic(60)`, circuitos c1–c4 a cerca de 12 km/h). O veículo real também é um HB20.

| Parâmetro | Padrão | Origem |
|---|---|---|
| `BVT_WHEELBASE_M` | 2,53 m | Ficha técnica do Hyundai HB20 (entre-eixos de 2.530 mm) |
| `BVT_SIMULATION_STEPS_PER_SECOND` | 60 | `DETERMINISTIC_FPS = 60` no `config.py` do simulador; `simulation_dt = 1/60` |
| `BVT_LOOKAHEAD_MIN_M` | 3,0 m | Curvas fechadas do campus |
| `BVT_MAX_SPEED_CORRECTION_MPS` | 1,0 m/s | Velocidade típica de 3,3 m/s |
| `BVT_ENU_ORIGIN_*` | vazio | Preencher com o georreferenciamento do mapa (QGIS) |
| `BVT_MAX_STEER_ANGLE_RAD`, `BVT_STEERING_SIGN` | 0,6 rad, −1 | **Calibrar** no mod do HB20 |

**Georreferenciamento.** Com `BVT_ENU_ORIGIN_LATITUDE/LONGITUDE/ALTITUDE`, todas as sessões
usam a mesma origem ENU. Assim, `BVT_SIM_ORIGIN_X/Y` (posição desse ponto no mundo do BeamNG)
e `BVT_SIM_ROTATION_DEG` (ângulo do eixo Leste em relação ao +X do mundo) ligam o ENU ao mapa
do Inmetro de forma fixa. Sem a origem fixa, o ENU nasce no 1º fix GPS de cada sessão; o modo
`fixed` só é coerente se o carro real sempre partir do mesmo ponto (o backend avisa no log).

**Rampas (circuito c2).** O EKF estima internamente o viés do acelerômetro longitudinal
(`b_ax`), que absorve `g·sen θ` nas rampas. A velocidade do OBD, referência da proposta, não
passa pelo *gating*. Sem isso, uma rampa de 5–6° levava a velocidade estimada a divergir
(erro médio de 1,5 m/s com ruído); com isso, o erro fica em cerca de 0,09 m/s.

### Reprodução de percursos do simulador (`tools/beamng_replay.py`)

Converte o `readable.csv` do `simulate.py` (percurso dirigido pela IA com a física do
BeamNG) em pacotes no formato do app, para avaliar o backend com uma trajetória fisicamente
plausível:

```bash
python -m tools.beamng_replay ../beamng/data/s_20261204_0900/readable.csv --evaluate [--noise]
python -m tools.beamng_replay readable.csv --out pacotes.jsonl
python -m tools.beamng_replay readable.csv --send ws://127.0.0.1:8000/ws/vehicle/replay_001
```

A ferramenta usa a mesma configuração do backend (mapeamento mundo ↔ ENU e origem). O
`simulate.py` atual grava a cerca de 1 Hz (`SIM_STEP_SLEEP = 1.0`), o que deixa as derivadas
(Yaw Rate, aceleração) grosseiras: a ferramenta avisa, e o recomendado é gravar a ≥ 20 Hz.

## 1. Arquitetura interna

```mermaid
flowchart LR
    App[App Flutter] -- WS /ws/vehicle/{id} --> VW[api/websockets.py]
    VW --> S[core/session.py<br/>Session]
    S --> P[processing/pipeline.py]
    P --> N[normalizer<br/>unidades · ENU · IMU]
    N --> RB[ingestion/reorder_buffer]
    RB --> E[EKF ou filtro complementar]
    E --> T[trajectory/trajectory.py]
    Sim[Cliente BeamNGpy] -- WS /ws/simulator/{id} --> SW[api/websockets.py]
    SW --> S
    S --> SY[simulator/synchronizer.py]
    SY --> PP[control/pure_pursuit.py]
    SY --> SC[control/speed_controller.py + pid.py]
    SY -- control_command --> Sim
    S --> R[(storage/repository.py<br/>SQLite em thread própria)]
    S --> M[monitoring/metrics.py]
```

Fluxo (proposta §3 do prompt e §10.1 da proposta):

1. **Recepção** do pacote do app → validação do envelope e de cada sensor
   separadamente (um bloco inválido não descarta os demais).
2. **Sequência**: duplicados, perdidos, fora de ordem, reinício do contador.
3. **Padronização** (SI), **ENU** (origem no 1º fix GPS da sessão), **IMU → veículo**
   com compensação da gravidade e dos offsets.
4. **Buffer de reordenação** pelo timestamp de **aquisição** (não pelo de chegada).
5. **Fusão** (EKF por padrão; filtro complementar disponível) → estado
   `X = [x, y, v, ψ, r, ax, ay]ᵀ`.
6. **Trajetória** (κ, δ, κ_GPS) e **alinhamento temporal** dos sensores.
7. **Telemetria virtual** → conversão para ENU, controle do tempo simulado.
8. **Ciclo de controle** periódico (20 Hz): comparação no mesmo instante e referencial,
   Pure Pursuit + PID, `control_command` com validade.
9. **Persistência** não bloqueante e **indicadores** por sessão.

### Estrutura de diretórios

```text
backend/
├── app/
│   ├── main.py               # create_app(): FastAPI, lifespan, manutenção de sessões
│   ├── __main__.py           # python -m app (uvicorn com WSS e limite de mensagem)
│   ├── config.py             # Settings (variáveis BVT_*)
│   ├── api/                  # websockets.py, rest.py, connection.py (auth, envio serializado)
│   ├── core/                 # session.py (Session/SessionManager), clock.py, mathutils.py, logging
│   ├── models/               # telemetry.py (contrato do app), simulator.py (contratos BeamNGpy), state.py
│   ├── ingestion/            # parser, sequence, reorder_buffer, clock_sync, sensor_health
│   ├── processing/           # units, geodesy, imu, normalizer, time_alignment, motion_model,
│   │                         # complementary, ekf, estimator_base, pipeline
│   ├── trajectory/           # geometry (κ, δ, Menger), trajectory (pontos, arco, interpolação)
│   ├── control/              # state_comparison, pure_pursuit, pid, speed_controller, commands
│   ├── simulator/            # frames (ENU↔BeamNG), virtual_tracker (tempo simulado), synchronizer
│   ├── storage/              # schema, repository (SQLite/memória/nulo)
│   └── monitoring/           # metrics (indicadores §11.2)
├── tools/beamng_replay.py    # percursos do simulador do Inmetro → pacotes do app
├── tests/                    # unit/, integration/, e2e/, performance/, support/, data/
├── docs/CONFORMIDADE.md      # matriz de rastreabilidade
├── pyproject.toml · requirements.txt · requirements-dev.txt · .env.example
```

| Módulo | Responsabilidade |
|---|---|
| `api/websockets.py` | Endpoints WS, autenticação, limite de tamanho, laço de controle por sessão |
| `api/rest.py` | `/health`, diagnóstico de sessões, métricas, trajetória, calibração da IMU |
| `core/session.py` | Estado isolado por sessão; orquestra ingestão, sincronização e registro |
| `ingestion/*` | Validação, sequência, reordenação/dedup/atraso, offset de relógio e latência, saúde dos sensores |
| `processing/*` | Unidades, ENU, IMU/calibração, alinhamento temporal, estimadores |
| `trajectory/*` | Curvatura, esterçamento (bicicleta), trajetória de referência |
| `control/*` | Erros real−virtual, Pure Pursuit, PID com anti-windup, comandos |
| `simulator/*` | Referencial do BeamNG, tempo simulado, ciclo de sincronização |
| `storage/*` | Persistência desacoplada (dados originais separados dos processados) |
| `monitoring/metrics.py` | Indicadores de desempenho por sessão |

## 2. Tecnologias e dependências

| Dependência | Uso | Justificativa |
|---|---|---|
| FastAPI | API e WebSockets | Exigida pela proposta |
| Uvicorn[standard] | Servidor ASGI (inclui `websockets`) | Execução, WSS, limite `ws_max_size` |
| Pydantic v2 / pydantic-settings | Contratos e configuração | Validação declarativa, rejeição de NaN/∞, variáveis de ambiente |
| NumPy | Matrizes do EKF e rotações | Álgebra linear |
| sqlite3 (biblioteca padrão) | Persistência | Sem servidor, arquivo único, WAL; ver §9 |
| pytest, pytest-cov, httpx, websockets | Somente testes | Testes, cobertura, `TestClient` e clientes WS reais |

**SciPy não foi adicionado**: os filtros necessários (passa-baixa de 1ª ordem com passo
variável, EKF) são poucos e implementados diretamente com NumPy, o que evita uma
dependência pesada sem ganho real.

## 3. Instalação e execução

Requer Python ≥ 3.11.

```bash
cd backend
python -m venv .venv
source .venv/bin/activate            # Windows: .venv\Scripts\activate
pip install -r requirements-dev.txt  # ou requirements.txt para produção
cp .env.example .env                 # ajuste os parâmetros
python -m app                        # lê .env; sobe em http://0.0.0.0:8000
```

Alternativa com uvicorn diretamente (informe o limite de mensagem):

```bash
uvicorn app.main:create_app --factory --host 0.0.0.0 --port 8000 --ws-max-size 65536
```

**Produção (WSS)**: defina `BVT_TLS_CERTFILE` e `BVT_TLS_KEYFILE` (o `python -m app` ativa
TLS) ou use um proxy reverso com TLS (nginx/Caddy) encaminhando `Upgrade: websocket`.
Defina também `BVT_AUTH_TOKEN`.

## 4. Endpoints

| Tipo | Caminho | Descrição |
|---|---|---|
| WS | `/ws/vehicle/{session_id}` | Telemetria do app (proposta §4) |
| WS | `/ws/simulator/{session_id}` | Comandos ↔ telemetria virtual (proposta §9) |
| GET | `/health` | Estado do servidor e da persistência (sem autenticação) |
| GET | `/api/sessions` | Sessões ativas |
| GET | `/api/sessions/{id}` | Estado estimado, sensores, calibração, último controle |
| GET | `/api/sessions/{id}/metrics` | Indicadores (§11.2), contadores, sequência, relógio |
| GET | `/api/sessions/{id}/trajectory?limit=N` | Últimos N pontos da trajetória (ENU) |
| PUT | `/api/sessions/{id}/calibration` | Calibração da IMU (ver §7.3) |
| GET | `/api/config` | Configuração efetiva (segredos mascarados) |

`session_id`: `[A-Za-z0-9_.-]{1,64}`. Uma nova conexão do mesmo papel na mesma sessão
substitui a anterior (fechada com código 4001). Códigos de fechamento: 1008 (não
autorizado/ID inválido/excesso de mensagens inválidas), 1009 (mensagem grande demais),
1013 (limite de sessões). Num servidor real, a rejeição antes do `accept` aparece ao
cliente como HTTP 403 no handshake.

## 5. Contratos WebSocket

Os exemplos completos (válidos e inválidos) ficam em `tests/data/`.

### 5.1 App → backend (`/ws/vehicle/{session_id}`) — proposta §4.1

```json
{
  "session_id": "session_001", "vehicle_id": "vehicle_001", "sequence": 1250,
  "gps": {"timestamp": 1794950000125, "latitude": -23.55052, "longitude": -46.63331,
          "speed": 15.2, "heading": 120.5, "horizontal_accuracy": 3.0},
  "imu": {"timestamp": 1794950000120,
          "accelerometer": {"x": 0.45, "y": 1.20, "z": 9.81},
          "gyroscope": {"x": 0.01, "y": 0.02, "z": 0.18}},
  "obd": {"timestamp": 1794950000115, "speed": 15.0, "rpm": 3200, "throttle_position": 35}
}
```

* `gps`, `imu` e `obd` são **opcionais** (sensores com frequências diferentes); cada um
  tem seu próprio `timestamp` (ms, época Unix, relógio do aparelho).
* Campos opcionais aceitos da tabela §3.2: `gps.altitude`, `gps.speed_accuracy`.
* Unidades: `gps.speed` m/s, `gps.heading` graus (rumo: 0° = Norte, sentido horário),
  acelerômetro m/s² **incluindo a gravidade** (configurável), giroscópio rad/s,
  `obd.speed` conforme `BVT_OBD_SPEED_UNIT`.
* Por padrão o backend **não responde** ao app (o contrato não define mensagens de volta).
  Com `BVT_VEHICLE_SEND_FEEDBACK=true` ele envia `connection_ack`, `status` e `error`.

### 5.2 Backend → cliente BeamNGpy: `control_command` — proposta §9.1

```json
{"type": "control_command", "session_id": "session_001", "sequence": 1250,
 "reference_timestamp": 1794950000125, "valid_until": 1794950000225, "simulation_dt": 0.01,
 "control": {"steering": 0.12, "throttle": 0.35, "brake": 0.0}}
```

* `sequence`: crescente por sessão (também entre reconexões).
* `reference_timestamp`: instante (ms, **relógio de aquisição do app**) do estado de
  referência usado.
* `valid_until`: **relógio do servidor** + `BVT_COMMAND_VALIDITY_MS`. O backend nunca envia
  um comando já expirado; o cliente deve descartar comandos com `valid_until` no passado e
  aplicar sua política de último comando válido/expiração (§8.5).
* `steering ∈ [−1, 1]`, `throttle, brake ∈ [0, 1]`, nunca `throttle>0` e `brake>0` juntos.

### 5.3 Cliente BeamNGpy → backend: `virtual_telemetry` — proposta §9.2

Formato exatamente igual ao da proposta. `acceleration`, `yaw_rate` e `controls_applied`
são opcionais. `simulation_time` deve ser monotônico; `wall_time` em ms (época Unix).

### 5.4 Mensagens auxiliares (propostas — **pendentes de confirmação da equipe**)

A proposta exige "confirmação de conexão", "sincronização" e "status" (§9, §9.4), mas não
define os formatos. O backend implementa os formatos abaixo; o cliente pode ignorá-los.

| `type` | Sentido | Campos |
|---|---|---|
| `connection_ack` | backend → cliente (logo após conectar) | `session_id, role, server_time, resumed, protocol_version` |
| `error` | backend → cliente | `session_id, server_time, code, detail` |
| `status` | ambos | `session_id, server_time, state, details` |
| `time_sync_request` | ambos | `t0` (ms, relógio de quem envia) |
| `time_sync_response` | ambos | `t0` (eco), `t1` (recepção), `t2` (envio) |

Com `BVT_SIM_TIME_SYNC_INTERVAL_S > 0`, o backend envia `time_sync_request` periodicamente;
se o cliente responder, o offset dos relógios é estimado (estilo NTP) e a latência passa a
ser medida de forma absoluta.

## 6. Algoritmos e fórmulas

| Tema | Fórmula / método | Arquivo |
|---|---|---|
| Velocidade | `v_m/s = v_km/h / 3.6` (aplicada uma única vez, no `normalizer`) | `processing/units.py` |
| ENU | WGS-84 → ECEF → ENU exato (origem = 1º fix com precisão aceitável) | `processing/geodesy.py` |
| Rumo GPS → yaw | `ψ = π/2 − heading_rad` (yaw anti-horário a partir do Leste) | `core/mathutils.py` |
| IMU → veículo | `a = R(a_disp − b_a) − [0,0,g]`, `ω = R(ω_disp − b_g)`, `R = Rz·Ry·Rx` | `processing/imu.py` |
| Autocalibração | Parado: `b_g = média(ω)`, nivelamento pela gravidade (rotação mínima de Rodrigues) | `processing/imu.py` |
| Alinhamento temporal | Interpolação linear entre amostras (sem atravessar falhas), retenção limitada por idade | `processing/time_alignment.py` |
| Orientação | `ψ(t) = ψ(t−1) + r·Δt`, corrigida pelo rumo GPS (complementar/EKF) | `processing/motion_model.py` |
| Filtro complementar | `s ← s + α·(z − s)`, `α = 1 − e^(−Δt/τ)`; integração inercial entre medições | `processing/complementary.py` |
| EKF | Modelo CTRA discreto, Jacobiana analítica, `Q` de ruído branco em jerk/acel. de guinada, Joseph, gating χ² (exceto OBD), estado auxiliar `b_ax` | `processing/ekf.py` |
| Curvatura | `κ = r/v` (None se `|v| < v_min`, saturada em `tan(δ_max)/L`) | `trajectory/geometry.py` |
| Curvatura GPS | Menger: `κ = 4·Área/(abc)` com pontos espaçados de 3 m | `trajectory/geometry.py` |
| Esterçamento | `δ = arctan(L·κ)` | `trajectory/geometry.py` |
| Erros | `e_x = x_r − x_v`, `e_y = y_r − y_v`, `e_v = v_r − v_v`, `e_ψ = wrap(ψ_r − ψ_v)` + erros longitudinal/lateral | `control/state_comparison.py` |
| Pure Pursuit | `L_d = clamp(L_min + k·v)`, `κ_d = 2 sen α / L_d`, `δ_d = arctan(L·κ_d)`; saturação, limite de taxa, filtro | `control/pure_pursuit.py` |
| PID | Derivada na medição filtrada, anti-windup por integração condicional, saturação, `dt` inválido ⇒ reinício | `control/pid.py` |
| Velocidade-alvo | `v* = v_ref + clamp(k_s·e_long)` ; `u>0` ⇒ acelerador, `u<0` ⇒ freio | `control/speed_controller.py` |
| Steering BeamNG | `steering = sinal·clamp(δ/δ_max, −1, 1)` | `control/commands.py` |
| ENU ↔ BeamNG | `p_sim = R(θ)·p_enu + o`, `ψ_sim = ψ_enu + θ` (`fixed` ou `first_fix`) | `simulator/frames.py` |
| Latência | `d = t_recepção − t_envio`; jitter `d − min(d)`; com NTP: `latência = d − offset` | `ingestion/clock_sync.py` |

Detalhes do EKF (estado, matrizes, medições, hipóteses) estão na docstring de
`app/processing/ekf.py`. Hipóteses principais: deslocamento para frente (OBD sem sinal),
deriva lateral desprezível (rumo GPS ≈ ψ) e pista aproximadamente plana.

### Ciclo de sincronização (proposta §10)

A cada `1/BVT_CONTROL_RATE_HZ` s, por sessão com simulador conectado:

1. Idade da referência = (agora no relógio do app, estimado pelo offset) − instante do estado.
   Mais que `BVT_MAX_REFERENCE_AGE_MS` ⇒ modo **safe** (acelerador 0, freio `BVT_SAFE_BRAKE`).
2. Telemetria virtual ausente ou mais velha que `BVT_MAX_VIRTUAL_AGE_MS` ⇒ **nenhum comando**.
3. Referência prevista para agora + latência do simulador, limitada a `BVT_MAX_PREDICTION_HORIZON_MS`.
4. Erros calculados com o estado real **no instante do estado virtual** (interpolado na
   trajetória), no referencial ENU.
5. Pure Pursuit + PID ⇒ `control_command` (modo **track**), ou **hold** quando referência e
   virtual estão parados.

## 7. Integração

### 7.1 Com o app Flutter

1. Conectar em `ws(s)://<host>:8000/ws/vehicle/<session_id>` (com `?token=` se configurado).
2. Enviar um JSON por pacote, no formato §5.1, com `sequence` crescente.
3. Reenviar o buffer local após reconexão é seguro: duplicados são descartados e os
   pacotes perdidos que chegarem depois são contabilizados como recuperados.
4. **Confirmar com o backend**: unidade de `obd.speed` (`BVT_OBD_SPEED_UNIT`) e se os eixos
   da IMU são enviados no referencial do aparelho ou do veículo (`BVT_IMU_MOUNT_*`).

### 7.2 Com o cliente BeamNGpy

1. Conectar em `ws(s)://<host>:8000/ws/simulator/<session_id>` (mesmo `session_id` do app).
2. Receber `connection_ack`; pode ser ignorado.
3. Enviar `virtual_telemetry` a cada passo (ou a cada N passos), com `simulation_time`
   monotônico. Recomenda-se ≥ 20 Hz.
4. Aplicar o `control_command` mais recente ainda válido (`valid_until`) com
   `Vehicle.control(steering=..., throttle=..., brake=...)`. Sem comando válido, aplicar a
   política segura definida pelo cliente (§8.5).
5. Opcional: responder a `time_sync_request` com `time_sync_response`.
6. **Confirmar com o backend**: sinal do `steering` (`BVT_STEERING_SIGN`), ângulo de roda
   para `steering=±1` (`BVT_MAX_STEER_ANGLE_RAD`), entre-eixos (`BVT_WHEELBASE_M`),
   convenção de `orientation.yaw` (rad, anti-horário a partir de +X do mundo) e o
   referencial de `velocity` (mundo).

### 7.3 Calibração da IMU via API

```bash
curl -X PUT http://localhost:8000/api/sessions/session_001/calibration \
     -H 'Content-Type: application/json' \
     -d '{"yaw_deg": -90, "gyro_bias": [0, 0, 0.01], "accel_bias": [0, 0, 0]}'
```

Aceita `rotation` (matriz 3×3 aparelho→veículo) **ou** `roll_deg/pitch_deg/yaw_deg`.

## 8. Testes

```bash
cd backend
pytest                                   # suíte completa (unit, integration, e2e, performance)
pytest -m "not e2e and not performance"  # rápido
pytest --cov=app --cov-report=term-missing
pytest tests/performance -s              # imprime os tempos medidos
```

* `tests/support/synthetic.py`: gerador de dados sintéticos com verdade de campo conhecida
  (GPS, IMU, OBD, ruído e bias configuráveis) no formato exato do contrato.
* `tests/support/fake_simulator.py` e `tests/support/closed_loop.py`: cliente de teste do
  protocolo BeamNGpy com **modelo cinemático de bicicleta**. **Não representa a física do
  BeamNG.tech**: os testes de malha fechada validam a lógica de controle e de sincronização,
  e não a fidelidade física.
* `tests/e2e/`: sobe o servidor real (uvicorn em subprocesso), com clientes WebSocket
  reais simulando app e simulador, incluindo WSS com certificado autoassinado.

## 9. Persistência

SQLite (arquivo `BVT_SQLITE_PATH`, modo WAL, permissão 0600), gravado por uma thread
dedicada a partir de uma fila. O processamento em tempo real nunca espera o disco; se a
fila encher, o registro é descartado e contado (`/health → storage.dropped`).

* **Originais**: `raw_packets` (JSON recebido, intacto), `raw_gps`, `raw_imu`, `raw_obd`,
  `raw_virtual_telemetry`.
* **Processados**: `processed_measurements`, `aligned_samples`, `estimated_states`,
  `trajectory_points`, `virtual_states`.
* **Controle e avaliação**: `control_commands`, `sync_errors`, `latency_samples`, `events`
  (falhas, perdas, desconexões, calibração), `metrics_snapshots`, `sessions`.

A interface `Repository` permite trocar o SQLite por PostgreSQL/TimescaleDB ou Parquet sem
alterar o restante do código.

## 10. Parâmetros que precisam de calibração

| Parâmetro | Por quê |
|---|---|
| `BVT_WHEELBASE_M`, `BVT_MAX_STEER_ANGLE_RAD`, `BVT_STEERING_SIGN` | Geometria e convenção do veículo virtual escolhido no BeamNG |
| `BVT_IMU_MOUNT_*`, `BVT_*_BIAS_*` | Montagem do smartphone no veículo |
| `BVT_OBD_SPEED_UNIT`, `BVT_OBD_SPEED_SIGMA_MPS` | Contrato do app e qualidade da ECU |
| Ruídos/σ do EKF (`BVT_*_SIGMA_*`, `BVT_EKF_Q_*`) | Qualidade real dos sensores do aparelho |
| `BVT_PID_*`, `BVT_LOOKAHEAD_*`, `BVT_ALONG_TRACK_GAIN` | Resposta dinâmica do veículo virtual |
| `BVT_SIM_ORIGIN_*`, `BVT_SIM_ROTATION_DEG` | Georreferenciamento do mapa no BeamNG |
| `BVT_MAX_REFERENCE_AGE_MS`, `BVT_MAX_PREDICTION_HORIZON_MS`, `BVT_COMMAND_VALIDITY_MS` | Latência real da rede |

Os valores padrão são pontos de partida, ajustados apenas com os dados sintéticos e o
modelo cinemático de teste.

## 11. Segurança

Implementado: validação estrita, rejeição de NaN/∞ e de valores fora de faixa física,
limite de tamanho de mensagem, limite de sessões, buffers e históricos limitados,
isolamento entre sessões, fechamento após excesso de mensagens inválidas, token opcional
(comparação em tempo constante), TLS (WSS), segredos apenas por variáveis de ambiente,
banco de dados com permissão 0600.


## 12. Limitações conhecidas

* Os resultados de malha fechada vêm de um modelo cinemático de teste, **não** do BeamNG.tech.
* A latência do app só é absoluta se os relógios estiverem sincronizados (NTP) ou se o app
  implementar `time_sync`; caso contrário o backend reporta o atraso aparente e o jitter.
  A idade da referência é subestimada pela latência mínima de rede.
* Sem orientação do aparelho no protocolo, o yaw de montagem precisa ser configurado; a
  autocalibração estima apenas o bias do giroscópio e o nivelamento.
* Ré não é suportada (a velocidade OBD não tem sinal).
* O gating do EKF usa o mesmo limiar χ² para medições 1D e 2D.
* O estado de viés `b_ax` deixa o pior caso de velocidade do EKF em pista plana um pouco
  maior (≈0,2–0,37 m/s nos testes com ruído, contra ≈0,2–0,28 m/s do complementar), em troca
  de não divergir em rampas. O filtro complementar não estima esse viés (erro ≈0,3 m/s em
  rampas de ±6°).
* Pure Pursuit "corta" curvas: o erro lateral em regime cresce com `L_d²/(2R)`. Nos testes
  de malha fechada (modelo cinemático) com o perfil Inmetro, a 12 km/h, o máximo ficou em
  0,5 m (R = 25 m) e 1,1 m (R = 12 m). Reduzir `BVT_LOOKAHEAD_*` diminui esse erro, ao custo de mais
  oscilação; um termo de *feedforward* de curvatura ou Stanley/MPC seriam evoluções naturais.
* Um retrocesso do relógio do aparelho é detectado (25 leituras seguidas "no passado") e
  reinicia estimador e trajetória; os dados desse intervalo são perdidos para a fusão (mas
  ficam registrados como originais).
