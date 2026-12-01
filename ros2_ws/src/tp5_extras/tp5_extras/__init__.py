"""
TP5, itens a parte do Robo Sniper.

  manipulacao  pick-and-place com MoveIt 2 no braco Panda (nos ROS 2)
  drone        missao de waypoints de um drone PX4 simulado (nos ROS 2)
  conducao     PID x Behavioral Cloning no MetaDrive (venv <ws>/.venv_tp4)
  reforco      PPO com Stable Baselines3 no highway-env (venv <ws>/.venv_tp5_rl)
  comparativo  tabela e grafico de barras PID x BC x PPO

Cada subpacote escolhe o seu ambiente Python: os dois primeiros rodam com o Python do sistema
(rclpy); os dois ultimos poem o venv deles na frente do sys.path ao serem importados.
"""
