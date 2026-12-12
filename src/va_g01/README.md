# va_g01

Pacote ROS 2 Jazzy de perceção LiDAR 3D (Velodyne VLP-16) desenvolvido pelo Grupo 01 para o **ATLASCAR2**.

## Execução Rápida

Com `ros2 launch` (carrega automaticamente `config/params.yaml` e o namespace `/g01`):
```bash
ros2 launch va_g01 perception.launch.py
```

Com argumentos personalizados:
```bash
ros2 launch va_g01 perception.launch.py namespace:=g01 params_file:=/caminho/para/params.yaml
```

Via Docker Compose (na raiz do repositório):
```bash
# Apenas o nó de perceção (subscreve /velodyne_points na rede ROS 2)
docker compose --profile percecao up

# Replay de um bag gravado + perceção + Foxglove (com offset e velocidade opcionais)
OFFSET=45 RATE=0.5 BAG=g01_resultados_20261127_131300 \
  docker compose --profile replay --profile percecao --profile foxglove up
```

## Arquitetura Interna

```text
src/va_g01/
├── config/
│   └── params.yaml                # Extrínsecos, ROI, ego-box, RANSAC, DBSCAN, margens
├── launch/
│   └── perception.launch.py       # Arranque do perception_node com parâmetros
├── va_g01/
│   ├── core/                      # Lógica pura (NumPy / Open3D, independente de ROS)
│   │   ├── preprocessor.py        # PointCloudPreprocessor: TF -> ego-box -> ROI -> voxel
│   │   ├── ground.py              # GroundSegmenter: plano da estrada via RANSAC
│   │   ├── road_boundaries.py     # RoadBoundaryDetector + fuse_obstacles_with_boundaries
│   │   ├── obstacles.py           # ObstacleDetector: DBSCAN 2D, subdivisão, OBBs e ameaças
│   │   └── parking.py             # ParkingSpotDetector (experimental, enable_parking=false)
│   ├── ros_utils/                 # Ponte ROS 2
│   │   ├── tf_publisher.py        # Publica /tf_static (base_link -> velodyne)
│   │   └── converter.py           # PointCloud2 <-> NumPy e MarkerArray (estrada, caixas, cena)
│   └── nodes/
│       ├── perception_node.py     # Orquestrador ROS 2 principal
│       └── calibration_ground.py  # Ferramenta one-shot de calibração do plano do solo
└── test/
    └── test_perception_core.py    # Testes unitários (pytest)
```

## Pipeline de Processamento

| Módulo | Componente | Entrada → Saída |
| --- | --- | --- |
| `preprocessor.py` | `PointCloudPreprocessor` | Nuvem `(N, 3)` em `velodyne` → transformação para `base_link`, remoção da ego-box, corte ROI e voxel downsampling. |
| `ground.py` | `GroundSegmenter` | Nuvem pré-processada → `(road_pcd, non_road_pcd, plane_model)` via Open3D RANSAC. |
| `obstacles.py` | `ObstacleDetector` | `non_road_pcd` → lista de `ObstacleBox` (OBBs orientadas em yaw com classificação `high` / `medium` / `low`). |
| `road_boundaries.py` | `RoadBoundaryDetector` | `non_road_pcd` + `plane_model` → `RoadBoundaries` (margens esquerda/direita, eixo central, largura e estado via polinómio + Filtro de Kalman). |
| `road_boundaries.py` | `fuse_obstacles_with_boundaries` | `boxes` + `bounds` → reclassifica ameaças (`high` dentro da via, `low` fora) e devolve distância ao obstáculo mais próximo na faixa. |
| `converter.py` | `scene_to_marker_array` (+ views) | Converte `boxes`, `bounds` e nuvens para `MarkerArray` (`/g01/cena_percecao`, `/g01/limites_estrada`, `/g01/caixas_obstaculos`) e `PointCloud2`. |
| `perception_node.py` | `PerceptionNode` | Subscreve `/velodyne_points`, agrega 1 volta (`frames_per_revolution`), corre o pipeline e publica todos os tópicos `/g01/*`. |

## Calibração Extrínseca (Opcional)

Para recalibrar `tf_roll` e `tf_pitch` a partir de um bag em piso plano:
```bash
ros2 run va_g01 calibration_ground --bag /data/<pasta_do_bag> --foxglove
```
