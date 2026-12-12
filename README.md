# VA - TP1 | Grupo 01 — Perceção LiDAR 3D (Velodyne VLP-16)

Sistema de aquisição, gravação (MCAP), processamento 3D e visualização modular para o **ATLASCAR2** em **ROS 2 Jazzy (Docker)**, fornecendo dados estruturados e vistas de **margens da estrada + obstáculos 3D** (em conjunto e separadamente).

![Vista integrada de perceção (/g01/cena_percecao)](docs/img/cena_percecao.png)

---

## 1. Arquitetura Modular

O processamento está separado da representação visual em dois nós ROS 2 independentes:

```text
/velodyne_packets ──► pointcloud ──► /velodyne_points
                                            │
                                            ▼
                                     perception_node
                           (processamento puro: ROI, RANSAC,
                            DBSCAN, Kalman, fusão estrada/obst.)
                                      │            │
            ┌─────────────────────────┘            └─────────────────────────┐
            ▼                                                                ▼
  /g01/percecao_dados (JSON)                                    /g01/estrada, /g01/obstaculos,
  /g01/estado (String)                                          /g01/velodyne_completo, /tf_static
            │
            ▼
    visualization_node  ──►  /g01/cena_percecao       (vista integrada: estrada + obstáculos)
                             /g01/limites_estrada     (vista individual: margens e eixo)
                             /g01/caixas_obstaculos   (vista individual: OBBs 3D por ameaça)
```

Outros grupos podem subscrever diretamente `/g01/percecao_dados` (sem depender de visualização) ou consumir as vistas `MarkerArray` no Foxglove / RViz2.

---

## 2. Interface ROS 2 (Tópicos)

Por omissão, os nós correm no namespace `/g01` (configurável via `GRUPO`) no referencial **`base_link`**, com QoS `RELIABLE` + `TRANSIENT_LOCAL` (compatível com subscritores `VOLATILE` e `TRANSIENT_LOCAL`).

### Entrada
| Tópico | Tipo | Frame | Descrição |
| --- | --- | --- | --- |
| `/velodyne_points` | `sensor_msgs/msg/PointCloud2` | `velodyne` | Nuvem de pontos do Velodyne VLP-16 (configurável via `input_topic`). |

### Saída do Processamento (`perception_node`)
| Tópico | Tipo | Frame | Descrição |
| --- | --- | --- | --- |
| `/g01/percecao_dados` | `std_msgs/msg/String` | `base_link` | **Dados estruturados em JSON** (estado, polinómios/pontos das margens, lista de obstáculos com centro/dimensões/yaw/distância/ameaça e `closest_lane_obstacle_m`). |
| `/g01/estado` | `std_msgs/msg/String` | — | Estado textual da via (`ESTRADA_OK`, `MARGEM_ESTIMADA`, `CRUZAMENTO`, `BLOQUEADO`), largura estimada e aviso `\| OBST. VIA <d>m`. |
| `/g01/estrada` | `sensor_msgs/msg/PointCloud2` | `base_link` | Pontos segmentados como pavimento (RANSAC). |
| `/g01/obstaculos` | `sensor_msgs/msg/PointCloud2` | `base_link` | Pontos não-estrada filtrados pela ROI e exclusão da ego-box. |
| `/g01/velodyne_completo` | `sensor_msgs/msg/PointCloud2` | `velodyne` | Volta completa agregada (`frames_per_revolution=2` mensagens). |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | `base_link` → `velodyne` | Extrínsecos calibrados (desativável via `publish_static_tf:=false` quando o URDF global do carro estiver ativo). |

### Saída da Visualização (`visualization_node`)
| Tópico | Tipo | Frame | Descrição |
| --- | --- | --- | --- |
| `/g01/cena_percecao` | `visualization_msgs/msg/MarkerArray` | `base_link` | **Vista integrada**: margens da estrada (`road_left`, `road_right`, `road_center`, `road_raw_edges`) + caixas 3D orientadas (`obstacles`). |
| `/g01/limites_estrada` | `visualization_msgs/msg/MarkerArray` | `base_link` | Vista individual das margens esquerda/direita, eixo central e candidatos brutos. |
| `/g01/caixas_obstaculos` | `visualization_msgs/msg/MarkerArray` | `base_link` | Vista individual das OBBs 3D dos obstáculos, coloridas por nível de ameaça após fusão com a via. |

#### Esquema de `/g01/percecao_dados` (JSON)
```json
{
  "stamp": {"sec": 1732713180, "nanosec": 123456789},
  "frame_id": "base_link",
  "state": "ESTRADA_OK",
  "status_text": "ESTRADA_OK | largura=4.4m | OBST. VIA 6.2m",
  "closest_lane_obstacle_m": 6.2,
  "road": {
    "width_m": 4.4,
    "left_estimated": false,
    "right_estimated": false,
    "left_coeffs": [0.001, -0.02, 2.2],
    "right_coeffs": [0.001, -0.02, -2.2],
    "left_points": [[2.0, 2.16, -0.22]],
    "right_points": [[2.0, -2.24, -0.22]],
    "center_points": [[2.0, -0.04, -0.22]]
  },
  "obstacles": [
    {
      "id": 0,
      "center": [6.2, 0.1, 0.5],
      "extent": [0.6, 0.5, 1.1],
      "yaw": 0.05,
      "quaternion": [0.0, 0.0, 0.025, 0.999],
      "distance_m": 6.2,
      "threat": "high",
      "longitudinal": false
    }
  ]
}
```

#### Legenda de Cores (`MarkerArray`)
- **Obstáculos (`ns: "obstacles"`, `Marker.CUBE`)**: **vermelho (`high`)** dentro da faixa / corredor bloqueado / compacto próximo; **laranja (`medium`)** discreto a média distância; **cinzento (`low`)** estruturas longitudinais (muros/sebes) ou fora da faixa.
- **Estrada (`road_left`, `road_right`, `road_center`, `Marker.LINE_STRIP`)**: **amarelo / verde** em `ESTRADA_OK`; **laranja / ciano** em `MARGEM_ESTIMADA`; **cinzento / azul claro** em `CRUZAMENTO`.

---

## 3. Parâmetros do Sensor e Rede (ATLASCAR2)

| Parâmetro | Valor | Onde configurar |
| --- | --- | --- |
| Modelo do sensor | Velodyne `VLP16` | `compose.yaml` (`driver` / `pointcloud`) |
| IP do sensor | `192.168.0.203` | `compose.yaml` (`device_ip`) |
| Porta UDP | `2368` (MTU normal `1500`) | `compose.yaml` (`port`) |
| IP estático do portátil | `192.168.0.100` (máscara `255.255.255.0`) | Interface Ethernet do Ubuntu |
| `frame_id` do sensor | `velodyne` | `compose.yaml` / `params.yaml` |
| Extrínsecos (`base_link → velodyne`) | `x=1.52, y=-0.36, z=1.425 m`; `roll=0.02, pitch=0.20, yaw=0.0 rad` | `src/va_g01/config/params.yaml` |
| Domínio / DDS ROS 2 | `ROS_DOMAIN_ID=42`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` | Variável de ambiente / `compose.yaml` |
| Volume de dados (bags) | `./data:/data` (no carro, apontar para SSD externo) | `compose.yaml` (`volumes`) |

---

## 4. Como Usar

### A. Operação ao Vivo no ATLASCAR2 (Ubuntu 24.04 nativo + Docker Engine)
Confirmar ligação ao Velodyne (`ping 192.168.0.203`) e arrancar o driver, conversão PointCloud2, perceção e visualização com um único comando:
```bash
docker compose build
docker compose up
```

Opções adicionais durante a aquisição:
```bash
# Gravar bag MCAP em ./data/ (formato: g01_velodyne_<data>_<percurso>)
PERCURSO=campus docker compose --profile gravar up

# Validar em tempo real no RViz2 (Linux X11)
xhost +local:docker
docker compose --profile rviz up
# ao terminar: xhost -local:docker

# Abrir ponte Foxglove (ws://localhost:8765)
docker compose --profile foxglove up
```
*(Em Linux, os bags gravados pelo contentor ficam pertencentes a `root`; para mover ou apagar: `sudo chown -R $USER data`.)*

### B. Integrar Apenas Perceção / Visualização (com `/velodyne_points` externo)
Se outro grupo ou um `compose.yaml` global já publicar `/velodyne_points` no mesmo `ROS_DOMAIN_ID`:
```bash
# Perceção + visualização (MarkerArrays)
ROS_DOMAIN_ID=42 docker compose up percecao visualizacao

# Apenas processamento (sem marcadores — consome /g01/percecao_dados e /g01/estado)
ROS_DOMAIN_ID=42 docker compose up percecao
```

### C. Reprodução Off-line de Bags Gravados (MCAP) + Foxglove
Coloca a pasta do bag em `./data/`:

**Linux:**
```bash
BAG=g01_resultados_20261127_131300 \
  docker compose --profile replay --profile foxglove up \
  reproduzir pointcloud percecao visualizacao foxglove
```

**Windows (Docker Desktop + PowerShell):**
```powershell
$env:COMPOSE_FILE = "compose.windows.yaml"   # uma vez por terminal
docker compose build
$env:BAG = "g01_resultados_20261127_131300"
docker compose --profile foxglove up
```
Variáveis opcionais: `OFFSET=45` (segundos iniciais) e `RATE=0.5` (velocidade). No Foxglove Studio, liga-te a `ws://localhost:8765`, seleciona **Display Frame = `base_link`** e ativa `/g01/cena_percecao` (ou as vistas individuais).

### D. Integrar `src/va_g01` Diretamente noutro Workspace ROS 2 Jazzy (sem Docker)
1. Copiar `src/va_g01` para o `src/` do workspace e instalar `numpy` e `open3d-cpu`.
2. Compilar e lançar:
```bash
colcon build --packages-select va_g01
source install/setup.bash
ros2 launch va_g01 perception.launch.py
```
Argumentos disponíveis: `namespace:=g01`, `params_file:=/caminho/params.yaml` e `enable_visualization:=true|false`.

---

## 5. Controlar Reprodução, Testes e Paragem

Controlar o `ros2 bag play` em tempo real (`Espaço` pausa, `→` avança 1 msg, `↑`/`↓` velocidade, `Ctrl+P` `Ctrl+Q` sai sem parar):
```bash
docker compose attach reproduzir
```

Correr testes unitários dentro do contentor:
```bash
docker compose run --rm percecao pytest /ws/src/va_g01/test
```

Parar e remover todos os contentores ativos:
```bash
docker compose down
```

---

## 6. Estrutura do Repositório

```text
.
├── Dockerfile                   # Imagem ROS 2 Jazzy + Velodyne + RViz2 + Foxglove + Open3D
├── compose.yaml                 # Linux / ATLASCAR2 (network_mode: host)
├── compose.windows.yaml         # Windows / Docker Desktop (network_mode: bridge + porta 8765)
├── .gitattributes               # Força fim de linha LF em Windows/Linux
├── docs/img/                    # Capturas de exemplo (estrada, obstáculos, cena fundida)
└── src/va_g01/                  # Pacote ROS 2 do Grupo 01
    ├── config/
    │   └── params.yaml          # Extrínsecos, ROI, ego-box e limiares de perceção
    ├── launch/
    │   └── perception.launch.py # Lança perception_node e visualization_node
    ├── va_g01/
    │   ├── core/                # Processamento geométrico puro (NumPy / Open3D)
    │   │   ├── preprocessor.py  # Transformação base_link, exclusão ego, ROI e voxel
    │   │   ├── ground.py        # Segmentação do plano do solo (RANSAC)
    │   │   ├── road_boundaries.py # Margens polinomiais, Kalman, estados e fusão
    │   │   ├── obstacles.py     # Clustering DBSCAN 2D, subdivisão, OBBs e ameaças
    │   │   └── parking.py       # Estacionamento experimental (desativado por omissão)
    │   ├── nodes/
    │   │   ├── perception_node.py     # Nó ROS 2 de processamento (/g01/percecao_dados, nuvens)
    │   │   ├── visualization_node.py  # Nó ROS 2 de visualização (/g01/cena_percecao, vistas)
    │   │   └── calibration_ground.py  # Calibração extrínseca do plano do solo
    │   └── ros_utils/
    │       ├── converter.py     # PointCloud2 <-> NumPy, serialização JSON e MarkerArray
    │       └── tf_publisher.py  # Publicação de /tf_static
    ├── test/
    │   └── test_perception_core.py
    ├── package.xml
    └── setup.py
```
