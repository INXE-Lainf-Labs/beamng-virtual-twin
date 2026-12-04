# Matriz de rastreabilidade — backend × `architecture-proposal.md` (v2.0)

Legenda de status:

* **IT**: implementado e testado.
* **IP**: implementado parcialmente.
* **ID**: implementado, mas dependente de integração (app, cliente BeamNGpy ou BeamNG.tech real).
* **NI**: não implementado.
* **FE**: fora do escopo do backend.

Caminhos de teste relativos a `backend/tests/`. `unit/x.py::Classe` indica a classe de
testes inteira.

| # | Requisito | Seção | Arquivo implementado | Teste correspondente | Status |
|---|---|---|---|---|---|
| 1 | Receber dados do app por WebSocket persistente | §2.2, §4 | `api/websockets.py` (`/ws/vehicle/{session_id}`) | `integration/test_websockets_api.py::TestVehicleEndpoint`, `e2e/test_e2e_server.py` | IT |
| 2 | WSS em produção | §4 | `__main__.py`, `config.py` (`BVT_TLS_*`) | `e2e/test_e2e_server.py::test_wss_with_tls` | IT |
| 3 | Estrutura do pacote (nomes/tipos exatos) | §4.1 | `models/telemetry.py`, `ingestion/parser.py` | `unit/test_ingestion.py::TestParser`, `tests/data/valid/*` | IT |
| 4 | Timestamp de aquisição por leitura | §4.1 | `models/telemetry.py`, `processing/normalizer.py` | `unit/test_ingestion.py::TestParser` | IT |
| 5 | Reconexão | §4.2 | Servidor: `api/connection.py` (substituição), `core/session.py` (`on_connect`/`resumed`). Reconexão automática: app | `test_websockets_api.py::test_disconnect_and_reconnect_keeps_session_state`, `test_session.py::test_reconnection_with_restarted_app_counter` | IT (lado do servidor) |
| 6 | Controle de sequência, pacotes perdidos e duplicados | §4.2, §9.4 | `ingestion/sequence.py` | `unit/test_ingestion.py::TestSequenceTracker`, `test_session.py::test_lost_duplicate_and_out_of_order_packets` | IT |
| 7 | Controle/monitoramento de latência | §4.2, §9.4, §10.3 | `ingestion/clock_sync.py`, `core/session.py` | `unit/test_ingestion.py::TestClockOffset`, `test_session.py::test_server_initiated_time_sync` | IP: latência absoluta só com relógios sincronizados ou `time_sync` (ver nota A) |
| 8 | Disponibilidade dos sensores | §4.2 | `ingestion/sensor_health.py` | `unit/test_ingestion.py::TestSensorHealth`, `test_pipeline_scenarios.py::test_missing_sensors_do_not_stop_estimation` | IT |
| 9 | Buffer (local no app; de processamento no backend) | §4.2 | `ingestion/reorder_buffer.py` | `unit/test_ingestion.py::TestReorderBuffer` | IT (buffer local do app: FE) |
| 10 | Identificação/isolamento da sessão | §4.2, §9.4 | `core/session.py` (`SessionManager`) | `test_websockets_api.py::TestConcurrentSessions`, `test_session.py::TestSessionManager` | IT |
| 11 | Registro de falhas | §4.2 | `core/session.py` (`events`), `storage/` | `test_session.py::test_invalid_packet_is_logged_and_session_continues` | IT |
| 12 | Padronização de unidades; `v = v_km/h / 3,6` | §5.1 | `processing/units.py`, `processing/normalizer.py` | `unit/test_math_units_geodesy.py::TestUnits`, `test_pipeline_scenarios.py::test_obd_speed_unit_is_configurable` | IT |
| 13 | IMU → referencial do veículo | §5.2, §3.4–3.5 | `processing/imu.py` | `unit/test_imu_alignment.py::TestImuTransformer` | IP: depende da rotação de montagem, que não vem no protocolo (nota B) |
| 14 | Compensação da gravidade | §5.2 | `processing/imu.py` | `unit/test_imu_alignment.py` | IT |
| 15 | Calibração (offset do giroscópio, orientação, gravidade) | §3.6 | `processing/imu.py` (`StaticCalibrator`), `api/rest.py` (PUT calibração) | `unit/test_imu_alignment.py::TestStaticCalibrator`, `test_pipeline_scenarios.py::test_gyro_bias_is_estimated_while_stopped_and_removed`, `test_websockets_api.py::test_calibration_endpoint` | IP: yaw de montagem não é observável parado (nota B) |
| 16 | Convenção de sinais (X frente, Y esquerda, Z cima, yaw à esquerda) | §3.6 | `models/state.py`, `core/mathutils.py`, `processing/imu.py` | `unit/test_math_units_geodesy.py::TestAngles`, `unit/test_control.py::test_lateral_offset_steers_back_with_correct_sign` | IT |
| 17 | Lat/lon → ENU local | §5.2, §2.2 | `processing/geodesy.py`, origem fixa opcional (`BVT_ENU_ORIGIN_*`) | `unit/test_math_units_geodesy.py::TestGeodesy`, `integration/test_session.py::TestGeoreferencedOrigin` | IT |
| 18 | Ordenar por timestamp, identificar atrasadas | §5.3 | `ingestion/reorder_buffer.py` | `test_pipeline_scenarios.py::test_out_of_order_packets_are_reordered_within_window`, `::test_messages_later_than_window_are_classified_late` | IT |
| 19 | Interpolação e dados ausentes | §5.3 | `processing/time_alignment.py` | `unit/test_imu_alignment.py::TestTimeAlignment` | IT |
| 20 | Estados com timestamp de referência | §5.3 | `models/state.py` (`EstimatedState.t`), `processing/pipeline.py` | `test_pipeline_scenarios.py` (comparação com a verdade no mesmo `t_ms`) | IT |
| 21 | Filtro complementar (primeiro) | §5.4 | `processing/complementary.py` | `unit/test_estimators.py::TestEstimatorsCommon`, `test_pipeline_scenarios.py` (complementary) | IT |
| 22 | EKF com `X=[x,y,v,ψ,r,ax,ay]ᵀ` | §5.4 | `processing/ekf.py`, `processing/motion_model.py` | `unit/test_estimators.py::TestEkfSpecifics`, `::TestMotionModel::test_jacobian_matches_finite_differences` | IT |
| 23 | Incerteza dos sensores; OBD como referência; offsets | §5.4 | `processing/ekf.py` (OBD sem gating, viés `b_ax`), `config.py` (σ) | `unit/test_estimators.py::test_obd_is_speed_reference`, `::TestAccelBias`, `integration/test_beamng_replay.py::test_up_and_down_ramps_with_noise_keep_speed_accurate` | IT |
| 24 | `ψ_t = ψ_{t−1} + rΔt` com correção GPS/fusão | §6.1 | `processing/motion_model.py`, estimadores | `unit/test_estimators.py::test_orientation_integration_formula`, `::test_heading_from_gps_course_and_gyro` | IT |
| 25 | `κ = r/v`, limitada em baixa velocidade, comparada com o GPS | §6.2 | `trajectory/geometry.py`, `trajectory/trajectory.py` | `unit/test_trajectory.py::TestGeometry`, `test_pipeline_scenarios.py::TestNoiselessScenarios::test_curves` | IT |
| 26 | `δ = arctan(Lκ)`, L configurável | §6.3 | `trajectory/geometry.py`, `config.py` | `unit/test_trajectory.py::test_bicycle_steering` | IT |
| 27 | Ponto de trajetória (t, X, Y, ψ, v, κ, ax, ay) | §6.4 | `models/state.py` (`TrajectoryPoint`), `trajectory/trajectory.py` | `unit/test_trajectory.py::TestReferenceTrajectory` | IT |
| 28 | Controle em malha fechada | §7 | `simulator/synchronizer.py` | `integration/test_sync_closed_loop.py`, `e2e/test_e2e_server.py` | ID: validado com modelo cinemático de teste, não com o BeamNG.tech |
| 29 | Erros `e_x, e_y, e_v, e_ψ` no mesmo referencial | §7.1 | `control/state_comparison.py`, `simulator/frames.py` | `unit/test_control.py::TestStateComparison`, `unit/test_storage_metrics_frames.py::TestSimFrames` | IT |
| 30 | Pure Pursuit com antecipação proporcional à velocidade | §7.2 | `control/pure_pursuit.py` | `unit/test_control.py::TestPurePursuit` | IT |
| 31 | PID de velocidade (acelerador/freio) | §7.3 | `control/pid.py`, `control/speed_controller.py` | `unit/test_control.py::TestPid`, `::TestSpeedController` | IT |
| 32 | ax, ay e r como referências adicionais, sem impô-las | §7.4 | `simulator/synchronizer.py` (*feedforward* de ax, métricas de erro), `monitoring/metrics.py` | `test_sync_closed_loop.py::test_full_session_tracking` | IT |
| 33 | Cliente BeamNGpy | §8 | — | — | FE |
| 34 | Δt = 0,01 s (`simulation_dt`) | §8.5 | `config.py` (`BVT_SIMULATION_STEPS_PER_SECOND`, `BVT_SIMULATION_DT`), `control/commands.py` | `test_sync_closed_loop.py::test_command_sequence_is_monotonic_and_contract_compliant`, `::test_explicit_simulation_dt_overrides_steps_per_second` | IT. Padrão 1/60 s para casar com o simulador do Inmetro (60 passos/s); 0,01 s configurável (nota G) |
| 35 | Política de último comando válido no cliente | §8.5 | Backend fornece `valid_until`; política: cliente | `tests/support/fake_simulator.py::CommandPolicy` (apenas teste) | FE |
| 36 | Endpoint `/ws/simulator/{session_id}` | §9 | `api/websockets.py` | `test_websockets_api.py::TestSimulatorEndpoint` | IT |
| 37 | Mensagens de sincronização e status | §9, §9.4 | `models/simulator.py`, `core/session.py` | `test_session.py::test_server_initiated_time_sync`, `::test_client_initiated_time_sync_is_answered`, `test_websockets_api.py::test_periodic_time_sync_requests` | IP: formato proposto pelo backend, pendente de confirmação (nota C) |
| 38 | `control_command` (contrato) | §9.1 | `models/simulator.py`, `control/commands.py` | `unit/test_control.py::TestCommands`, `tests/data/valid/control_command_proposal_example.json` | IT |
| 39 | Validade temporal do comando | §9.1, §9.4 | `control/commands.py`, `api/websockets.py` (não envia comando expirado) | `unit/test_control.py::test_contract_fields_and_validity`, `test_session.py::test_expired_commands_detected` | IT (base de tempo: nota D) |
| 40 | `virtual_telemetry` (contrato) | §9.2 | `models/simulator.py`, `simulator/virtual_tracker.py` | `test_session.py::test_proposal_example_virtual_telemetry_is_accepted` | IT |
| 41 | Mapear campos do BeamNGpy | §9.2 | — | — | FE (cliente) |
| 42 | Tempo simulado monotônico; tempo real para latência; relação registrada | §9.3 | `simulator/virtual_tracker.py`, `storage/schema.py` (`virtual_states`) | `test_session.py::test_simulation_time_monotonicity_and_reset`, `unit/test_storage_metrics_frames.py::TestSimTimeTracker` | IT |
| 43 | Confirmação de conexão | §9.4 | `connection_ack` | `test_websockets_api.py::test_bidirectional_flow_produces_valid_commands` | IP: formato proposto (nota C) |
| 44 | Detecção de mensagens atrasadas | §9.4 | `ingestion/sequence.py`, `ingestion/reorder_buffer.py` | `unit/test_ingestion.py` | IT |
| 45 | Recuperação após desconexão | §9.4 | `api/websockets.py`, `core/session.py` | `test_websockets_api.py::test_simulator_reconnection_is_resumed` | IT |
| 46 | Ciclo de sincronização | §10.1 | `simulator/synchronizer.py`, `api/websockets.py::control_loop` | `test_session.py::TestControlTick`, `test_sync_closed_loop.py` | ID (nota E) |
| 47 | Estratégia: Pure Pursuit, PID, correção de erros espaciais, dinâmica lateral | §10.2 | `simulator/synchronizer.py`, `control/speed_controller.py` | `test_sync_closed_loop.py::test_start_with_spatial_offset_converges` | IT |
| 48 | Controle de orientação dedicado | §10.2 | Orientação corrigida implicitamente pelo Pure Pursuit (geometria do alvo) | `test_sync_closed_loop.py::test_curves_from_rest` (e_ψ) | IP: não há malha de orientação separada (nota F) |
| 49 | Física do simulador ativa; sem sobrescrever posição/orientação | §1, §7.4, §10.2 | Contrato só contém steering/throttle/brake | `unit/test_control.py::test_contract_fields_and_validity` | IT |
| 50 | Medir latência total; idade da referência; previsão limitada; limitar comandos atrasados | §10.3 | `core/session.py`, `simulator/synchronizer.py` | `test_session.py::test_prediction_is_limited_to_horizon`, `::test_stale_reference_produces_safe_command` | IP: latência total absoluta (nota A) |
| 51 | Armazenar todas as sessões; originais separados dos processados | §11.1 | `storage/schema.py`, `storage/repository.py` | `test_session.py::test_valid_packet_is_stored_raw_and_processed_separately`, `unit/test_storage_metrics_frames.py::TestSqliteRepository`, `e2e/test_e2e_server.py` | IT |
| 52 | Indicadores (posição, orientação, velocidade, aceleração, Yaw Rate, latência, perdas, processamento, passo) | §11.2 | `monitoring/metrics.py`, `core/session.py` | `test_sync_closed_loop.py::test_full_session_tracking`, `unit/test_storage_metrics_frames.py::TestMetrics` | IT |
| 53 | Testes: parado, reta, curvas abertas/fechadas, aceleração, frenagem, sessão completa | §11.3 | `tests/support/synthetic.py`, `tools/beamng_replay.py` (percursos gravados no BeamNG) | `test_pipeline_scenarios.py`, `test_sync_closed_loop.py`, `test_beamng_replay.py` | ID: sintéticos; ferramenta pronta para percursos reais do BeamNG; validação com veículo real pendente |
| 54 | Estrutura `backend/app/{api,models,ingestion,processing,trajectory,control,simulator,storage}` + `tests/` | §12 | `backend/` | — | IT (acrescidos `core/` e `monitoring/`) |
| 55 | `shared/` e `documentation/` na raiz | §12 | — | — | FE (fora de `backend/`, não autorizado a criar) |
| 56 | App: coleta, OBD, calibração no aparelho | §3 | — | — | FE |
| 57 | Separação aquisição/estimação/controle/simulação | §14 | Pacotes separados | — | IT |

## Notas

* **A. Latência.** Sem sincronização de relógios, `t_recepção − t_aquisição` mistura o
  offset dos relógios com a latência. O backend reporta o atraso aparente, o jitter
  (`d − min d`) e, com `time_sync` (ou NTP nos dispositivos), a latência absoluta. O app não
  tem mensagem de sincronização no contrato atual.
* **B. Referencial da IMU.** O protocolo não traz a orientação do aparelho. A rotação de
  montagem é configurável (env ou API); a autocalibração estima o bias do giroscópio e o
  nivelamento. Falta confirmar se o app já envia os eixos no referencial do veículo
  (§3.3 atribui isso ao app; §5.2, ao backend).
* **C. Mensagens auxiliares.** `connection_ack`, `status`, `error` e `time_sync_*` são
  formatos propostos. Não alteram os contratos existentes e podem ser ignorados pelo cliente.
* **D. Base de tempo de `valid_until`.** Usa o relógio do servidor; `reference_timestamp`
  usa o relógio de aquisição do app. O cliente deve ter o relógio sincronizado com o
  servidor (NTP) para avaliar `valid_until`, ou a equipe pode decidir por outra convenção.
* **E. Integração.** A malha fechada foi validada apenas com o modelo cinemático de teste.
  A validação física requer o cliente BeamNGpy e o BeamNG.tech.
* **F. Controle de orientação.** O Pure Pursuit corrige a orientação ao apontar o veículo
  para o ponto-alvo. Uma malha dedicada (ex.: Stanley, com termo de erro de rumo) pode ser
  acrescentada se a validação no BeamNG indicar necessidade.

* **G. Passo da simulação.** A proposta exemplifica 0,01 s; o simulador do Inmetro usa
  `set_deterministic(60)`. O padrão segue o simulador (1/60 s) e é configurável.

## Ambiguidades registradas (requerem confirmação da equipe)

1. Unidade de `obd.speed` (tabela §3.1: km/h; exemplo §4.1: sem unidade). Padrão km/h,
   configurável por `BVT_OBD_SPEED_UNIT`.
2. `gps.heading` interpretado como rumo de bússola (0° = Norte, sentido horário).
3. Quem transforma a IMU para o referencial do veículo (app ou backend) — nota B.
4. Convenções do BeamNG: sinal do `steering`, ângulo de roda para `steering = ±1`,
   `orientation.yaw` (rad, anti-horário a partir de +X), `velocity` no referencial do mundo.
5. `virtual_telemetry.sequence`: tratado como contador próprio do cliente (não como eco do
   `sequence` do comando).
6. Base de tempo de `valid_until` — nota D.
7. Georreferenciamento do mapa no BeamNG (`fixed` com origem/rotação configuradas, ou
   `first_fix`).
8. Formato das mensagens de confirmação, status e sincronização — nota C.
