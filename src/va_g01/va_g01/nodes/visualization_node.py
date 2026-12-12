"""Nó de visualização 3D do Grupo 01 (separado do processamento).

Subscreve a informação processada publicada por `perception_node` e converte-a
em `MarkerArray` para Foxglove Studio e RViz2.

Subscreve (relativo ao namespace, p. ex. /g01/...):
  percecao_dados      std_msgs/String                 JSON estruturado da perceção

Publica (relativo ao namespace, p. ex. /g01/...):
  cena_percecao       visualization_msgs/MarkerArray  vista integrada: margens + obstáculos
  limites_estrada     visualization_msgs/MarkerArray  vista individual: margens e eixo central
  caixas_obstaculos   visualization_msgs/MarkerArray  vista individual: OBBs 3D por ameaça
  estacionamento      visualization_msgs/MarkerArray  (opcional, quando enable_parking=true)
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray

from va_g01.ros_utils.converter import json_to_marker_arrays

latched_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class VisualizationNode(Node):
    def __init__(self):
        super().__init__("visualization_node")

        self.declare_parameter("data_topic", "percecao_dados")
        data_topic = self.get_parameter("data_topic").value

        self.sub = self.create_subscription(
            String, data_topic, self._on_data, latched_qos
        )
        self.pub_scene = self.create_publisher(
            MarkerArray, "cena_percecao", latched_qos
        )
        self.pub_boundaries = self.create_publisher(
            MarkerArray, "limites_estrada", latched_qos
        )
        self.pub_boxes = self.create_publisher(
            MarkerArray, "caixas_obstaculos", latched_qos
        )
        self.pub_parking = None

        self.get_logger().info(
            f"va_g01 visualization_node pronto (input={data_topic})."
        )

    def _on_data(self, msg: String):
        try:
            boxes_arr, boundaries_arr, scene_arr, parking_arr = json_to_marker_arrays(
                msg.data
            )
        except Exception as exc:
            self.get_logger().error(
                f"Erro ao descodificar percecao_dados: {exc}",
                throttle_duration_sec=5.0,
            )
            return

        self.pub_scene.publish(scene_arr)
        self.pub_boundaries.publish(boundaries_arr)
        self.pub_boxes.publish(boxes_arr)

        if parking_arr is not None:
            if self.pub_parking is None:
                self.pub_parking = self.create_publisher(
                    MarkerArray, "estacionamento", latched_qos
                )
            self.pub_parking.publish(parking_arr)


def main():
    rclpy.init()
    node = VisualizationNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
