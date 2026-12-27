
# Código para controle da navegação autônoma do robô
# utilizando o Nav2, enviando objetivos de navegação (waypoints)
# definidos em um arquivo YAML.
#
# Funcionamento:
# - Carrega os waypoints armazenados no arquivo YAML.
# - Aguarda a disponibilidade do servidor de navegação do Nav2.
# - Envia os objetivos de navegação sequencialmente.
# - Acompanha o progresso da navegação por meio dos feedbacks.
# - Identifica quando um waypoint foi alcançado com sucesso.
# - Publica informações sobre os waypoints alcançados.
# - Publica a finalização da missão após alcançar o último waypoint.

# Importação das bibliotecas
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

# Importação das mensagens e ações utilizadas na navegação
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Int32, Bool
from action_msgs.msg import GoalStatus

# Importação das bibliotecas para localização do pacote e manipulação de arquivos
from ament_index_python.packages import get_package_share_directory

import math
import os
import yaml

class WaypointNav(Node):

	def __init__(self):
		super().__init__('waypoint_nav_node')
	
		self.get_logger().info("==== INICIANDO WAYPOINT NAV NODE ====")
	
		# ====================
		# CLIENTE DE NAVEGAÇÃO
		# ====================
  
		self.client = ActionClient(
			self,
			NavigateToPose,
			'navigate_to_pose'
		)
	
		# ====================
		# PUBLISHER DE WAYPOINTS ALCANÇADOS
		# ====================
  
		self.wp_pub = self.create_publisher(
			Int32,
			'/waypoint_reached',
			10
		)

		# ====================
		# PUBLISHER MISSÃO FINALIZADA
		# ====================
  
		self.mission_pub = self.create_publisher(
            Bool,
            '/mission_finished',
            10
        )
		
		# ====================
		# CARREGAMENTO DOS WAYPOINTS
		# ====================
  
		self.waypoints = self.load_waypoints_from_file()
		
		if not self.waypoints:
			self.get_logger().error(
				"Nenhum waypoint carregado. Encerrando nó."
			)
			return
			
		# ====================
		# ESTADOS INTERNOS DO NÓ
		# ====================
  
		# Estados internos
		self.current_wp_index = 0
		self.goal_active = False
		self.waiting = False

		# Timer inicial para aguardar Nav2
		self.start_timer = self.create_timer(
			2.0,
			self.try_start_navigation
		)

		# Flag para quando o waypoint for atingido
		self.waypoint_reached = False

	# ====================
	# LEITURA DO ARQUIVO YAML
	# ====================
 
	def load_waypoints_from_file(self):
		waypoints = []

		try:
			# Obtém o diretório de instalação do pacote ROS2
			package_share = get_package_share_directory(
				'limo_waypoint_nav'
			)

			# Define o caminho do arquivo YAML com os waypoints
			file_path = os.path.join(package_share, 'points_mission1.yaml')

			self.get_logger().info(f"Lendo arquivo: {file_path}")

			# Abre o arquivo e realiza a leitura dos dados em formato YAML
			with open(file_path, 'r') as file:
				data = yaml.safe_load(file)

			# Verifica se o arquivo possui a estrutura esperada
			if not data or 'waypoints' not in data:
				self.get_logger().error(
					"Arquivo YAML inválido ou sem a chave 'waypoints'."
				)
				return waypoints

			# Percorre os waypoints e extrai suas informações
			for index, wp in enumerate(data['waypoints']):

				try:
					# Obtém o nome, as coordenadas e a orientação do waypoint
					nome = wp['nome']
					x = float(wp['x'])
					y = float(wp['y'])
					yaw = float(wp['yaw'])

					# Adiciona o waypoint validado à lista
					waypoints.append({
						'nome': nome,
						'x': x,
						'y': y,
						'yaw': yaw
					})

					# Registra no log as informações do waypoint carregado
					self.get_logger().info(
						f"Waypoint carregado: {nome} "
						f"(x={x:.2f}, y={y:.2f}, yaw={yaw:.3f})"
					)

				# Identifica possíveis erros nos dados de cada waypoint
				except (KeyError, TypeError, ValueError) as e:
					self.get_logger().warning(
						f"Waypoint {index} inválido: {e}"
					)

		# Trata a ausência do arquivo de configuração
		except FileNotFoundError:
			self.get_logger().error(
				"Arquivo points.yaml não encontrado."
			)

		# Trata outros erros durante a leitura do arquivo
		except Exception as e:
			self.get_logger().error(
				f"Erro ao ler points.yaml: {e}"
			)

		# Informa a quantidade de waypoints carregados
		self.get_logger().info(
			f"Foram carregados {len(waypoints)} waypoints."
		)

		return waypoints

	# ====================
	# INICIALIZAÇÃO DA NAVEGAÇÃO
	# ====================
 
	def try_start_navigation(self):
		if not self.client.wait_for_server(timeout_sec=1.0):
			self.get_logger().info(
				"Aguardando Nav2 (navigate_to_pose)..."
			)
			return
	
		self.get_logger().info("Nav2 disponível. Iniciando navegação.")
		self.start_timer.cancel()
		self.send_next_waypoint()
	
	# ====================
	# ENVIO DO PRÓXIMO WAYPOINT
	# ====================
 
	def send_next_waypoint(self):
		# Verifica se já existe um objetivo ativo ou se o nó está aguardando
		if self.goal_active or self.waiting:
			return

		# Verifica se todos os waypoints já foram processados
		if self.current_wp_index >= len(self.waypoints):
			return

		# Obtém as informações do waypoint atual
		wp = self.waypoints[self.current_wp_index]
		nome = wp['nome']
		x = wp['x']
		y = wp['y']
		yaw = wp['yaw']

		# Cria a mensagem de objetivo de navegação
		goal_msg = NavigateToPose.Goal()
		goal_msg.pose = PoseStamped()
		goal_msg.pose.header.frame_id = 'map'
		goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

		# Define a posição desejada do robô no mapa
		goal_msg.pose.pose.position.x = x
		goal_msg.pose.pose.position.y = y

		# Converte a orientação yaw para os componentes do quaternion
		goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
		goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

		# Atualiza os estados internos antes de enviar o objetivo
		self.last_feedback = None
		self.goal_active = True

		# Registra no log as informações do waypoint enviado
		self.get_logger().info(
			f"Indo para waypoint {self.current_wp_index}: {nome} "
			f"(x={x:.2f}, y={y:.2f}, yaw={yaw:.3f}, "
			f"qz={goal_msg.pose.pose.orientation.z:.3f}, "
			f"qw={goal_msg.pose.pose.orientation.w:.3f})"
		)

		# Envia o objetivo de forma assíncrona e registra o callback de feedback
		send_future = self.client.send_goal_async(
			goal_msg,
			feedback_callback=self.feedback_callback
		)
		send_future.add_done_callback(self.goal_response_callback)

	# ====================
	# ACOMPANHAMENTO DO FEEDBACK
	# ====================
 
	def feedback_callback(self, feedback_msg):
		fb = feedback_msg.feedback
		self.last_feedback = fb
		pos = fb.current_pose.pose.position
		self.get_logger().info(
			f"[FEEDBACK] Pos atual: ({pos.x:.2f}, {pos.y:.2f}) | "
			f"Distância restante: {fb.distance_remaining:.2f}m | "
			f"Recoveries: {fb.number_of_recoveries} | "
			f"Tempo: {fb.navigation_time.sec}s",
			throttle_duration_sec=1.0
		)

	# ====================
	# VERIFICAÇÃO DO RESULTADO DA NAVEGAÇÃO
	# ====================
 
	def goal_result_callback(self, future):
		self.goal_active = False

		# Mapeia os códigos de status da action para nomes legíveis
		status_names = {
			GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
			GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
			GoalStatus.STATUS_EXECUTING: 'EXECUTING',
			GoalStatus.STATUS_CANCELING: 'CANCELING',
			GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
			GoalStatus.STATUS_CANCELED: 'CANCELED',
			GoalStatus.STATUS_ABORTED: 'ABORTED',
		}

		try:
			# Obtém o resultado da execução da navegação
			result_response = future.result()
			status = result_response.status
		except Exception as e:
			self.get_logger().error(f"Erro no resultado da navegação: {e}")
			return

		# Recupera os dados do waypoint atual e seu status
		wp = self.waypoints[self.current_wp_index]
		status_str = status_names.get(status, str(status))

		# Verifica se a navegação foi concluída sem sucesso
		if status != GoalStatus.STATUS_SUCCEEDED:
			self.get_logger().error(
				f"Falha ao ir para o waypoint {self.current_wp_index} "
				f"({wp['nome']}). Status: {status} ({status_str})"
			)
			if self.last_feedback:
				# Registra a última posição e as informações disponíveis antes da falha
				pos = self.last_feedback.current_pose.pose.position
				self.get_logger().error(
					f"Último feedback antes da falha -> "
					f"Pos: ({pos.x:.2f}, {pos.y:.2f}) | "
					f"Dist restante: {self.last_feedback.distance_remaining:.2f}m | "
					f"Recoveries: {self.last_feedback.number_of_recoveries}"
				)
			else:
				# Informa quando não houve recebimento de feedback
				self.get_logger().error(
					"Nenhum feedback recebido antes da falha (abortou imediatamente no BT/Planner)."
				)
			return

		# Registra a chegada bem-sucedida ao waypoint
		self.get_logger().info(
			f"Chegou no waypoint {self.current_wp_index}: {wp['nome']}"
		)

		# Publica o índice do waypoint alcançado no tópico /waypoint_reached
		msg = Int32()
		msg.data = self.current_wp_index
		self.wp_pub.publish(msg)

		# Verifica se o waypoint alcançado é o último da missão
		if self.current_wp_index == len(self.waypoints) - 1:
			self.get_logger().info("==== MISSÃO FINALIZADA ====")

			# Publica a confirmação de finalização da missão
			mission_msg = Bool()
			mission_msg.data = True
			self.mission_pub.publish(mission_msg)
			return

		# Aguarda 10 segundos antes de avançar para o próximo waypoint
		self.waiting = True
		self.wait_timer = self.create_timer(10.0, self.advance_waypoint)
		
	# ====================
	# RESPOSTA AO ENVIO DO OBJETIVO
	# ====================
 
	def goal_response_callback(self, future):
		goal_handle = future.result()
		
		if not goal_handle.accepted:
			self.get_logger().error("Goal rejeitado pelo Nav2.")
			self.goal_active = False
			return
		
		self.get_logger().info("Goal aceito. Navegando...")

		# Aguarda o resultado da navegação de forma assíncrona
		result_future = goal_handle.get_result_async()
		result_future.add_done_callback(self.goal_result_callback)
		
	# ====================
	# AVANÇO PARA O PRÓXIMO WAYPOINT
	# ====================
 
	def advance_waypoint(self):
		if not self.waiting:
			return
		
		# Cancela o timer de espera e atualiza o estado da navegação
		self.wait_timer.cancel()
		self.waiting = False
		self.current_wp_index += 1

		# Inicia a navegação para o próximo waypoint
		self.send_next_waypoint()
	
# ====================
# MAIN
# ====================

def main(args=None):
	rclpy.init(args=args)
	node = WaypointNav()
	
	try:
		rclpy.spin(node)
	except KeyboardInterrupt:
		node.get_logger().info("Encerrando nó por Ctrl+C")
		rclpy.shutdown()
	
# ====================
# EXECUÇÃO
# ====================

if __name__ == '__main__':
	main()