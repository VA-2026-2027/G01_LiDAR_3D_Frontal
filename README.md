# VA - TP1 | Grupo 01 — Perceção LiDAR 3D (Velodyne VLP-16)

Sistema de aquisição, gravação (MCAP) e perceção 3D em tempo real para o **ATLASCAR2** em **ROS 2 Jazzy (Docker)**, fornecendo a fusão de **margens da estrada + obstáculos 3D** e as respetivas vistas individuais.

![Vista integrada de perceção (/g01/cena_percecao)](docs/img/cena_percecao.png)

---

## 1. Interface ROS 2 (Tópicos)

Por omissão, o nó `perception_node` corre no namespace `/g01` (configurável via `GRUPO`) e publica no referencial **`base_link`** com QoS `RELIABLE` + `TRANSIENT_LOCAL` (compatível com subscritores `VOLATILE` e `TRANSIENT_LOCAL`).

### Entrada
| Tópico | Tipo | Frame | Descrição |
| --- | --- | --- | --- |
| `/velodyne_points` | `sensor_msgs/msg/PointCloud2` | `velodyne` | Nuvem de pontos do Velodyne VLP-16 (configurável via parâmetro `input_topic`). |

### Saída Principal (Fusão Estrada + Obstáculos)
| Tópico | Tipo | Frame | Descrição |
| --- | --- | --- | --- |
| `/g01/cena_percecao` | `visualization_msgs/msg/MarkerArray` | `base_link` | **Vista integrada**: combina limites da estrada (`road_left`, `road_right`, `road_center`, `road_raw_edges`) e caixas 3D orientadas dos obstáculos (`obstacles`) já reclassificados em função da faixa. |
| `/g01/estado` | `std_msgs/msg/String` | — | Estado textual da via (`ESTRADA_OK`, `MARGEM_ESTIMADA`, `CRUZAMENTO`, `BLOQUEADO`), largura estimada e aviso `\| OBST. VIA <d>m` se houver obstáculo dentro da faixa. |

### Vistas Individuais e Nuvens
| Tópico | Tipo | Frame | Descrição |
| --- | --- | --- | --- |
| `/g01/limites_estrada` | `visualization_msgs/msg/MarkerArray` | `base_link` | Apenas margens esquerda/direita (`LINE_STRIP`), eixo central (`LINE_STRIP`) e candidatos brutos (`POINTS`). |
| `/g01/caixas_obstaculos` | `visualization_msgs/msg/MarkerArray` | `base_link` | Apenas caixas 3D orientadas (`CUBE`, `ns="obstacles"`) com cor por nível de ameaça após fusão com as margens. |
| `/g01/estrada` | `sensor_msgs/msg/PointCloud2` | `base_link` | Pontos segmentados como pavimento (RANSAC). |
| `/g01/obstaculos` | `sensor_msgs/msg/PointCloud2` | `base_link` | Pontos fora do pavimento dentro da ROI (já sem a ego-box do carro e com voxel downsampling). |
| `/g01/velodyne_completo` | `sensor_msgs/msg/PointCloud2` | `velodyne` | Volta completa agregada (`frames_per_revolution=2` mensagens consecutivas). |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | `base_link` → `velodyne` | Transformação extrínseca calibrada para o ATLASCAR2 (`x=1.52, y=-0.36, z=1.425, roll=0.02, pitch=0.20, yaw=0.0`). |

#### Legenda dos Marcadores (`MarkerArray`)
- **Obstáculos (`ns: "obstacles"`, `Marker.CUBE`)** — pose com centro `(x, y, z)` e orientação `yaw`, dimensões em `scale`:
  - **Vermelho (`high`)**: obstáculo dentro da faixa de rodagem (ou corredor bloqueado), ou objeto compacto/vertical próximo.
  - **Laranja (`medium`)**: obstáculo discreto a distância moderada.
  - **Cinzento (`low`)**: estruturas grandes/longitudinais (muros, sebes) ou obstáculos fora das margens da faixa.
- **Estrada (`ns: "road_left"`, `"road_right"`, `"road_center"`, `Marker.LINE_STRIP`)** — 25 pontos 3D entre `x = 2.0 m` e `x = 12.0 m`:
  - **Amarelo / Verde**: ambas as margens medidas (`ESTRADA_OK`).
  - **Laranja / Ciano**: uma margem reconstruída com a largura estimada (`MARGEM_ESTIMADA`).
  - **Cinzento / Azul claro**: cruzamento ou zona aberta em *coasting* (`CRUZAMENTO`).

---

## 2. Como Usar (Outros Grupos)

### Opção A — Correr apenas a perceção via Docker (integração no ATLASCAR2 ou com bag/driver externo)
Se `/velodyne_points` já estiver a ser publicado na rede ROS 2 (definir o mesmo `ROS_DOMAIN_ID`, por omissão `42`):
```bash
docker compose build
ROS_DOMAIN_ID=42 docker compose --profile percecao up
```
*(Para abrir também a ponte Foxglove na porta `8765`, adicionar `--profile foxglove`.)*

### Opção B — Correr sobre um bag gravado (MCAP) + Foxglove
Coloca a pasta do bag em `./data/` e executa:

**Linux:**
```bash
BAG=g01_resultados_20261127_131300 docker compose --profile replay --profile percecao --profile foxglove up
```

**Windows (Docker Desktop — usa rede bridge e expõe `localhost:8765`):**
```powershell
$env:BAG="g01_resultados_20261127_131300"; docker compose -f compose.windows.yaml --profile replay --profile percecao --profile foxglove up
```

Variáveis opcionais para o replay: `OFFSET=45` (segundos iniciais), `RATE=0.5` (velocidade).

No **Foxglove Studio**, liga-te a `ws://localhost:8765`, seleciona **Display Frame = `base_link`** e ativa `/g01/cena_percecao` (ou as vistas individuais `/g01/limites_estrada`, `/g01/caixas_obstaculos`, `/g01/estrada`, `/g01/obstaculos` e `/g01/estado`).

### Opção C — Integrar o pacote `va_g01` noutro workspace ROS 2 Jazzy (sem Docker)
1. Copiar `src/va_g01` para a pasta `src/` do teu workspace.
2. Instalar dependências Python: `numpy` e `open3d-cpu`.
3. Compilar e lançar:
```bash
colcon build --packages-select va_g01
source install/setup.bash
ros2 launch va_g01 perception.launch.py
```
Argumentos opcionais do launch: `namespace:=g01` e `params_file:=/caminho/para/params.yaml`.

---

## 3. Aquisição ao Vivo e Gravação (ATLASCAR2)

1. Configurar a interface Ethernet com IP estático `192.168.0.100` (máscara `255.255.255.0`) e confirmar ligação ao Velodyne (`ping 192.168.0.203`).
2. Arrancar driver + gravador MCAP (guarda em `./data/`):
```bash
docker compose --profile sensor --profile gravar up
```
*(Opcional: juntar `--profile percecao --profile foxglove` para correr e visualizar a perceção em tempo real durante a recolha. Usar `Ctrl+C` para terminar a gravação com segurança.)*

---

## 4. Controlar Reprodução e Parar Contentores

Ligar o terminal ao leitor do bag para pausar ou avançar mensagem a mensagem:
```bash
docker compose attach reproduzir
```
- **Espaço**: pausar / retomar
- **Seta Direita (`→`)**: avançar uma mensagem (em pausa)
- **Seta Cima / Baixo**: ajustar velocidade em ±10%
- **`Ctrl+P` seguido de `Ctrl+Q`**: sair do `attach` sem parar o contentor

Parar e remover todos os contentores ativos:
```bash
docker compose down
```

---

## 5. Testes Unitários

Dentro do contentor:
```bash
docker compose run --rm percecao pytest /ws/src/va_g01/test
```

---

## 6. Estrutura do Repositório

```text
.
├── Dockerfile                   # Imagem ROS 2 Jazzy + Velodyne + Foxglove + Open3D
├── compose.yaml                 # Linux / ATLASCAR2 (host network): sensor, replay, percecao, gravar, foxglove
├── compose.windows.yaml         # Windows (Docker Desktop, bridge + porta 8765): replay, percecao, gravar, foxglove
├── docs/img/                    # Capturas de exemplo (estrada, obstáculos, cena fundida)
└── src/va_g01/                  # Pacote ROS 2 principal
    ├── config/
    │   └── params.yaml          # Extrínsecos, ROI, ego-box e limiares de perceção
    ├── launch/
    │   └── perception.launch.py # Launch file configurável (namespace + params_file)
    ├── va_g01/
    │   ├── core/                # Processamento geométrico puro (NumPy / Open3D)
    │   │   ├── preprocessor.py  # Transformação base_link, exclusão ego, ROI e voxel
    │   │   ├── ground.py        # Segmentação do plano do solo (RANSAC)
    │   │   ├── road_boundaries.py # Margens polinomiais, Kalman, estados e fusão
    │   │   ├── obstacles.py     # Clustering DBSCAN 2D, subdivisão, OBBs e ameaças
    │   │   └── parking.py       # Estacionamento experimental (desativado por omissão)
    │   ├── nodes/
    │   │   ├── perception_node.py     # Nó ROS 2 principal (/g01/*)
    │   │   └── calibration_ground.py  # Calibração extrínseca do plano do solo
    │   └── ros_utils/
    │       ├── converter.py     # Conversão PointCloud2 <-> NumPy e MarkerArray
    │       └── tf_publisher.py  # Publicação de /tf_static
    ├── test/
    │   └── test_perception_core.py
    ├── package.xml
    └── setup.py
```
