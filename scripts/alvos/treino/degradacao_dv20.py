# Degradacao "tipo DV20" aplicada DURANTE O TREINO, sobre a imagem ja na escala da rede (640 px).
# Os renders continuam limpos no disco; cada epoca sorteia uma degradacao diferente.
#
# Calibrada em 28/09/2026 com camera\medir_camera.py (40 quadros de cena parada) e comparada com os
# renders do dataset v2, tudo na escala de 640 px (1280x720 -> 640x360, como no Pi/Hailo):
#   largura das bordas mais nitidas (p10 / p20):  DV20 1,75 / 2,25 px   renders 0,75-1,00 / 1,00-1,25 px
#   -> equivale a desfoque gaussiano sigma ~0,75 OU reduzir para ~65% e ampliar de volta
#   ruido: DV20 ~0,15 (espacial) e ~1 nivel entre quadros -> a camera ja limpa o ruido; aqui so um pouco
#   cor media: R/G 0,98, B/G 1,01 -> leve puxada para o azul
# Se trocar de camera: rode medir_camera.py com a nova, ajuste as faixas abaixo e confira com
# comparar_degradacao.py.
import albumentations as A
import cv2


def degradacao_dv20(forcar=False):
    """Lista de transformacoes Albumentations para `model.train(augmentations=...)`.
    forcar=True aplica sempre (usado so na imagem de comparacao)."""
    return [
        A.Sequential([
            # 1) imagem macia: um OU outro, em volta do valor medido (sigma 0,75 / escala 0,65)
            A.OneOf([
                A.GaussianBlur(blur_limit=0, sigma_limit=(0.45, 1.1), p=1.0),
                A.Downscale(scale_range=(0.5, 0.8),
                            interpolation_pair={"downscale": cv2.INTER_AREA, "upscale": cv2.INTER_LINEAR}, p=1.0),
            ], p=1.0 if forcar else 0.85),
            # 2) robo andando devagar: borrao de movimento curto, raro
            A.MotionBlur(blur_limit=(3, 5), p=0.0 if forcar else 0.10),
            # 3) ruido leve (a DV20 limpa quase tudo; pouca luz no local real pode aumentar)
            A.GaussNoise(std_range=(0.002, 0.015), per_channel=True, noise_scale_factor=1.0, p=0.3),
            # 4) contraste mais baixo e brilho variando, como camera barata
            A.RandomBrightnessContrast(brightness_limit=(-0.1, 0.1), contrast_limit=(-0.25, 0.05), p=0.4),
            # 5) balanco de branco errado (temperatura de cor da luz), com tendencia ao azul
            A.PlanckianJitter(mode="blackbody", temperature_limit=(4500, 10000), sampling_method="uniform", p=0.4),
            # 6) compressao do fluxo MJPEG
            A.ImageCompression(quality_range=(50, 90), p=0.5),
        ], p=1.0 if forcar else 0.8),       # 20% das imagens passam limpas
    ]
