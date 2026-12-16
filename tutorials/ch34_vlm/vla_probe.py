"""
VLA가 무엇을 입력받고 무엇을 내놓는지 직접 확인한다 (34-1).

공개 VLA인 SmolVLA(lerobot/smolvla_base)에 30장 장면 영상, 관절 상태, 작업 문장을 넣고
행동 묶음(action chunk)의 모양과 추론 시간을 잰다. ROS 2와 연결하지 않는다.

pip install "lerobot[smolvla]"
python vla_probe.py frame.png --task "pick up the red cube" --repeat 20
"""
import argparse
import statistics
import time

from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
import numpy as np
from PIL import Image
import torch


def main():
    """모델을 올리고 같은 관측으로 행동 묶음을 repeat번 예측한다."""
    p = argparse.ArgumentParser()
    p.add_argument('image')
    p.add_argument('--model', default='lerobot/smolvla_base')
    p.add_argument('--task', default='pick up the red cube')
    p.add_argument('--repeat', type=int, default=20)
    a = p.parse_args()
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'

    t = time.perf_counter()
    policy = SmolVLAPolicy.from_pretrained(a.model).to(dev).eval()
    pre, post = make_pre_post_processors(policy.config, a.model)
    print(f'로드 {time.perf_counter() - t:.1f} s, 매개변수 '
          f'{sum(x.numel() for x in policy.parameters()) / 1e6:.0f} M, 장치 {dev}')
    print('입력 특징:', {k: tuple(v.shape) for k, v in policy.config.input_features.items()})
    print('출력 특징:', {k: tuple(v.shape) for k, v in policy.config.output_features.items()})
    print('행동 묶음 길이(chunk_size):', policy.config.chunk_size,
          '/ 한 번에 실행할 개수(n_action_steps):', policy.config.n_action_steps)

    rgb = np.asarray(Image.open(a.image).convert('RGB'), dtype=np.float32) / 255.0
    img = torch.from_numpy(rgb).permute(2, 0, 1)  # (3, H, W), 0~1
    obs = {'task': a.task}
    for k, f in policy.config.input_features.items():
        if 'image' in k:
            obs[k] = img  # 카메라가 여럿인 모델이지만 같은 영상 하나를 모든 자리에 넣는다
        else:
            obs[k] = torch.zeros(f.shape)  # 관절 상태: 모두 0으로 둔다
    batch = pre(obs)

    times = []
    with torch.inference_mode():
        for i in range(a.repeat + 1):
            if dev == 'cuda':
                torch.cuda.synchronize()
            t = time.perf_counter()
            chunk = policy.predict_action_chunk(batch)
            if dev == 'cuda':
                torch.cuda.synchronize()
            if i > 0:  # 첫 호출은 준비 작업이 섞이므로 뺀다
                times.append(time.perf_counter() - t)
    actions = post(chunk)
    print('행동 묶음 모양:', tuple(actions.shape), '(배치, 단계, 행동 차원)')
    print('첫 단계 행동:', np.round(actions[0, 0].float().cpu().numpy(), 3).tolist())
    print(f'추론 중앙값 {statistics.median(times) * 1000:.0f} ms, '
          f'최대 {max(times) * 1000:.0f} ms ({a.repeat}회)')
    if dev == 'cuda':
        print(f'GPU 메모리 최대 {torch.cuda.max_memory_allocated() / 2**20:.0f} MiB')


if __name__ == '__main__':
    main()
