# va_g01

Pacote ROS 2 Jazzy de perceção LiDAR 3D (Velodyne VLP-16) desenvolvido pelo Grupo 01 para o **ATLASCAR2**, com separação modular entre **processamento** (`perception_node`) e **visualização** (`visualization_node`).

## Execução Rápida

Com `ros2 launch` (lança `perception_node` + `visualization_node` no namespace `/g01` com `config/params.yaml`):
```bash
ros2 launch va_g01 perception.launch.py
```

Apenas processamento (sem marcadores de visualização — publica `/g01/percecao_dados`, `/g01/estado` e nuvens):
```bash
ros2 launch va_g01 perception.launch.py enable_visualization:=false
```

Com argumentos personalizados:
```bash
ros2 launch va_g01 perception.launch.py namespace:=g01 params_file:=/caminho/para/params.yaml
```

Via Docker Compose (na raiz do repositório):
```bash
# Aquisição ao vivo (driver + pointcloud + percecao + visualizacao)
docker compose up

# Apenas perceção + visualização sobre /velodyne_points externo
docker compose up percecao visualizacao

# Replay de bag em Linux + Foxglove
OFFSET=45 RATE=0.5 BAG=g01_resultados_20261127_131300 \
  docker compose --profile replay --profile foxglove up \
  reproduzir pointcloud percecao visualizacao foxglove
```

## Arquitetura Interna

```text
src/va_g01/
├── config/
│   └── params.yaml                # Extrínsecos, ROI, ego-box, RANSAC, DBSCAN, margens
├── launch/
│   └── perception.launch.py       # Lança perception_node e (opcionalmente) visualization_node
├── va_g01/
│   ├── core/                      # Lógica pura (NumPy / Open3D, independente de ROS)
│   │   ├── preprocessor.py        # PointCloudPreprocessor: TF -> ego-box -> ROI -> voxel
│   │   ├── ground.py              # GroundSegmenter: plano da estrada via RANSAC
│   │   ├── road_boundaries.py     # RoadBoundaryDetector + fuse_obstacles_with_boundaries
│   │   ├── obstacles.py           # ObstacleDetector: DBSCAN 2D, subdivisão, OBBs e ameaças
│   │   └── parking.py             # ParkingSpotDetector (experimental, enable_parking=false)
│   ├── ros_utils/                 # Ponte ROS 2
│   │   ├── tf_publisher.py        # Publica /tf_static (base_link -> velodyne)
│   │   └── converter.py           # PointCloud2 <-> NumPy, JSON estruturado e MarkerArrays
│   └── nodes/
│       ├── perception_node.py     # Nó de processamento (dados estruturados + nuvens + estado)
│       ├── visualization_node.py  # Nó de visualização (MarkerArrays para Foxglove / RViz2)
│       └── calibration_ground.py  # Ferramenta one-shot de calibração do plano do solo
└── test/
    └── test_perception_core.py    # Testes unitários (pytest)
```

## Separação de Responsabilidades

| Módulo | Componente | Entrada → Saída |
| --- | --- | --- |
| `preprocessor.py` | `PointCloudPreprocessor` | Nuvem `(N, 3)` em `velodyne` → transformação para `base_link`, remoção da ego-box, corte ROI e voxel downsampling. |
| `ground.py` | `GroundSegmenter` | Nuvem pré-processada → `(road_pcd, non_road_pcd, plane_model)` via Open3D RANSAC. |
| `obstacles.py` | `ObstacleDetector` | `non_road_pcd` → lista de `ObstacleBox` (OBBs orientadas em yaw com classificação `high` / `medium` / `low`). |
| `road_boundaries.py` | `RoadBoundaryDetector` | `non_road_pcd` + `plane_model` → `RoadBoundaries` (margens esquerda/direita, eixo central, largura e estado via polinómio + Filtro de Kalman). |
| `road_boundaries.py` | `fuse_obstacles_with_boundaries` | `boxes` + `bounds` → reclassifica ameaças (`high` dentro da via, `low` fora) e devolve distância ao obstáculo mais próximo na faixa. |
| `perception_node.py` | `PerceptionNode` | Subscreve `/velodyne_points`, executa o pipeline core e publica `/g01/percecao_dados` (JSON), `/g01/estado`, `/g01/estrada`, `/g01/obstaculos`, `/g01/velodyne_completo` e `/tf_static`. |
| `visualization_node.py` | `VisualizationNode` | Subscreve `/g01/percecao_dados` e publica os `MarkerArray`s `/g01/cena_percecao` (vista fundida), `/g01/limites_estrada` e `/g01/caixas_obstaculos`. |

## Calibração Extrínseca (Opcional)

Para recalibrar `tf_roll` e `tf_pitch` a partir de um bag em piso plano:
```bash
ros2 run va_g01 calibration_ground --bag /data/<pasta_do_bag> --foxglove
```
