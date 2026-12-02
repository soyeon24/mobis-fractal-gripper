# 프랙탈 바이스(휘플트리) 접촉면 그리퍼 — 문헌 조사

> 대상: Hyundai Mobis Robotics Challenge 그리퍼 팀
> 핵심 아이디어: 각 손가락 마디(phalanx)와 손바닥 안쪽 면에 fractal-vise / whippletree(중첩 반원 arc-slide) 접촉 구조를 넣어 2/3/4지 핸드 어디든 적용
> 작성 방식: 각 논문은 arXiv / DOI / 출판사 / 저자 연구실 페이지를 직접 열어 확인함. 확인하지 못한 항목은 **UNVERIFIED** 로 표시.
> 고유 항목 43개(논문 39 + 책 3 + 특허 1), 문제별로 정리. 번호(예: 2-2)로 서로 참조함.

---

## 핵심 시사점

1. **선행연구는 적고 최근에 몰려 있어 차별성 주장이 가능하다.** 프랙탈 바이스 계열 그리퍼는 Kunze 특허(1913) 이후 사실상 Tisdale & Burdick(ICRA 2024, 두 편), Huang et al.(arXiv 2024 → Sci. Rep. 2025), GOAT 휘플트리 그리퍼(IROS 2021) 정도다. 다지 핸드에 휘플트리를 쓴 사례(Yale MyoAdapt 1-7, Cuellar의 FDM 의수 1-8)는 모두 **손가락 사이 구동력 분배**용이었다. 이번 검색에서는 **모든 마디와 손바닥 안쪽에 휘플트리/프랙탈 접촉 패드를 둔 2/3/4지 핸드는 찾지 못했다.** 따라서 "접촉면 수준의 프랙탈 분배 + 손가락 수와 무관한 모듈"을 핵심 차별점으로 내세울 수 있다. 다만 "세계 최초"라고 단정하지는 말고 "확인된 범위에서"라고 표현하는 것이 안전하다.
2. **자동 복귀는 검증된 구현이 세 가지 있고, 복원 강성에는 상한과 하한이 있다.** 구현 방법은 (a) 세그먼트 사이 코일 스프링(Huang, T-slot + 롤핀 고정, 1-4), (b) 일체형 플렉서 관절 자체를 스프링으로 쓰는 방법(Tisdale, 1-2), (c) 출력 반원형 판스프링(Cuellar, 1-8)이다. Kunze 특허에도 이미 스프링/자석 복귀가 적혀 있다. **하한:** 복원 토크가 슬라이드·관절 마찰보다 커야 한다(Backus & Dollar는 베어링 stiction을 이기는 최소 강성을 골랐다, 2-2). **상한:** 강성이 클수록 복귀는 빨라지지만 접촉력 분배가 비대칭이 된다(Tisdale 1-2, 마이크로스파인 2-1의 1/n 강성 스케일링, 휘플트리 베어링 1-9). 실무 규칙으로는 *복원 토크 ≈ arc-slide 마찰 토크 × 1.5–2* 로 잡고, 이 값이 요소 하나의 정상 접촉 모멘트보다 충분히 작은지(예: 10% 이하) 확인할 것을 권장한다.
3. **FDM에서는 마디당 프랙탈 깊이 n=2가 현실적인 한계다.** Huang et al.은 단이 늘수록 부품이 작아져 강도가 떨어진다는 이유로 n=3을 n=2로 줄였다(PLA FDM). Tisdale이 n=3을 만든 것은 멀티머티리얼 PolyJet 출력이었다. 손바닥처럼 넓은 면에만 n=3을 쓰는 혼합 구성이 타당하다.
4. **출력 규칙(문제 3).**
   - arc-slide의 원호가 XY(빌드판) 평면에 놓이도록 회전축을 Z에 평행하게 출력한다. 곡면 정밀도와 층간 하중 모두에 유리하다(Cuellar 지침 5·10, 3-1).
   - print-in-place 간극은 0.5 mm 이상으로 둔다(3-1). 슬라이드 홈은 Huang식 반쪽 분할(half-and-half) + 나사 조립도 대안이다.
   - 층 높이는 노즐 지름/층 높이 비가 2–4가 되도록 한다. 0.4 mm 노즐이면 0.1–0.2 mm이고, 층 높이가 크면 층간 강도가 최대 3.5배 떨어진다(3-4).
   - 응력이 걸리는 강체 세그먼트는 PLA가 유리하다. 같은 수명에서 PETG보다 높은 응력을 견디고 강성도 약 2배다(3-3). 출력 스프링·플렉서의 장수명 응력은 **UTS의 약 10%** 이하로 잡는다(3-2). 변위가 정해진 플렉서는 탄성계수가 낮은 PETG가 같은 변위에서 응력이 낮다는 점도 함께 계산한다.
   - 핀 관절은 금속 핀 + 출력 보스로 하고, 끝단거리 e/D ≥ 3을 확보해 갑작스러운 쪼개짐 파괴를 피한다(3-7).
5. **접촉점이 많다고 "쥐는 힘 총량"이 줄지는 않는다. 줄어드는 것은 압력이고, 들어올리기를 쉽게 만드는 것은 감싸기와 손바닥 지지다.** 순수 마찰 집기에서는 필요한 총 수직력이 ΣN ≥ W/μ로 정해진다. 다점 접촉의 실제 이득은 접촉 압력 분산(파손 방지), 접촉 법선이 물체 아래를 받치는 감싸기 파지, 그리고 form closure 접근이다. 평면 물체는 4점, 3D 물체는 7점이면 마찰 없이도 구속된다(4-2, 4-5). Backus & Dollar의 시험에서는 손바닥이나 손가락 뿌리에 닿지 않은 망치가 들어올릴 때 미끄러졌다(2-2). 그러므로 **손바닥 프랙탈 패드 + 무거운 물체를 손바닥 쪽으로 끌어들이는 파지 순서**가 무거운 물체 과제의 핵심이다. 발표 자료에서도 "접촉점 증가 → 파지력 감소"라고 쓰기보다 "압력 분산 + 감싸기 파지"로 표현하는 편이 정확하다.
6. **감자칩 같은 취성 물체는 최대 접촉 압력을 제한해야 한다.** Maruyama et al.은 접촉 압력을 파단 압력의 0.5배 이하로 제어해 감자칩을 5/5 성공했다(4-9). 프랙탈 패드가 압력을 나누는 효과에 더해, 모터 전류 제한이나 간단한 힘 센싱으로 총 파지력 상한을 두는 제어를 병행해야 한다(4-10). 패드 끝은 둥글게 만든다.
7. **구동기는 1–2개로 충분하고, 환경을 활용하면 얇은 물체와 케이블 과제가 쉬워진다.** 휘플트리/차동으로 여러 손가락을 1모터로 구동한 사례(5-3 SDM hand, 1-7, 1-8)와, 테이블 같은 환경 구속을 이용한 수동 집기 ↔ 퍼올리기 전환(5-7 Yoon & Kim, 5-6 Eppner et al.)을 함께 쓰면 케이블 하네스와 얇은 물체 대응 전략이 된다. 물체를 놓은 뒤 평평한 면에 손가락을 눌러 패드를 중립으로 되돌리는 **환경 기반 리셋**(2-5)도 스프링 보조 수단으로 쓸 수 있다.
8. **심사위원 연구와 연결점이 분명하다.**
   - 김기훈 교수(POSTECH): 완전 수동 손가락 + 환경 구속 활용(5-7).
   - 문형필 교수(SKKU): 탄성 인대 기반 전방향 **자기 복원(self-recovery) 관절**(6-3). 우리 팀의 패드 복원 문제와 직접 연결된다. PLA/TPU FDM 3지 그리퍼(6-3)도 있다.
   - 박용래 교수(SNU): 길항 텐던 구동 + 신축 촉각센서 손가락(6-2).

### 확인 상태 메모
- **UNVERIFIED / 일부 미확인:**
  - 1-3 Fractal Hand-I: Hand-II 본문과 리뷰 사이트 목록에서만 확인했고, 독립된 IEEE/arXiv 페이지는 찾지 못함.
  - 5-2 Laliberté & Gosselin 1998: DOI는 확인, 권·쪽수 미확인.
  - 5-5 Odhner et al. IJRR 2014: 권·쪽수 미확인.
  - 4-9 Maruyama IROS 2013: 쪽수 미확인.
  - 5-7 Yoon & Kim: DOI 미확인(권·호·쪽은 인용 문헌에서 확인).
  - 6-1 KULEX-Hand와 ICORR 2019: CV 목록으로만 확인.
- 나머지 항목은 arXiv, 출판사, Crossref, 저자/연구실 PDF 중 하나 이상에서 서지를 직접 확인했다.

---

## 문제 1. Fractal vise / whippletree 그리퍼·손가락 선행 연구

### 1-1. P. Kunze, "Device for obtaining intimate contact with, engaging, or clamping bodies of any shape," U.S. Patent 1,059,545, 1913.
- 링크: https://patents.google.com/patent/US1059545A (특허 번호는 아래 1-3, 1-4 논문의 참고문헌에서 확인)
- 요약: 프랙탈 바이스의 원조 특허. 각 조(jaw)를 4단의 부채꼴(sector) 요소로 나누고, 각 단은 도브테일 슬라이딩 홈(arc slide) 안에서 제한된 각도로 회전한다. 특허 본문에 "물체를 뺀 뒤 스프링이나 자석으로 초기 위치로 복귀시킬 수 있다"고 이미 언급되어 있다(1-4 논문의 특허 요약 인용).
- 활용: 문제 1(원형 구조), 문제 2(스프링/자석 복귀가 특허 시절부터 제안된 방식임을 근거로 제시 가능).

### 1-2. M. G. A. Tisdale, J. W. Burdick, "The Fractal Hand-II: Reviving a Classic Mechanism for Contemporary Grasping Challenges," IEEE ICRA 2024, pp. 4133–4139. DOI: 10.1109/ICRA57147.2024.10611267 (arXiv:2309.08766)
- 링크: https://arxiv.org/abs/2309.08766 , https://ieeexplore.ieee.org/document/10611267/
- 요약: Kunze의 프랙탈 바이스를 "Fractal Finger"로 일반화하고, 두 손가락을 하나의 닫힘 액추에이터로 묶어 평행 그리퍼에 장착 가능한 적응형 핸드를 제안. 원래의 arc-slide 대신 **원형 비틀림 플렉서 피벗(유연 실린더 + 양옆 강성 플랜지)** 으로 관절을 만들고, Stratasys Objet 멀티머티리얼 프린터로 한 번에 출력(n=3단, 100×90×20 mm, 37 g). 플렉서 관절 자체가 스프링 역할을 해서 물체를 놓으면 중립 자세로 돌아오며, **관절이 뻣뻣할수록 복귀는 빠르지만 손끝 접촉력 비대칭이 커진다**고 보고. 휘플트리 기구는 변위(workspace)가 작다는 한계를 지적.
- 활용: 문제 1(가장 직접적인 선행 연구), 문제 2(플렉서 복귀 강성 vs 힘 분배 균일성의 트레이드오프 — 팀이 복원 스프링 강성을 정할 때 핵심 근거), 문제 3(print-in-place 단일 출력 사례).

### 1-3. J. W. Burdick, M. G. A. Tisdale, "The Fractal Hand-I: A Non-anthropomorphic, but Synergistic, Adaptable Gripper," ICRA 2024 (Fractal Hand-II의 동반 논문)
- 링크: Fractal Hand-II 참고문헌 [1]에 "(submitted) ICRA 2024, also available as arXiv"로 기재. 독립된 arXiv/IEEE 페이지는 찾지 못함 → **UNVERIFIED (존재는 Hand-II 본문에서 확인, 서지 세부사항 미확인)**
- 요약(Hand-II 본문 기준): 특정 클래스의 Fractal Finger/Hand의 기구학과 파지 특성을 다루며, Kunze 기구의 관절 구조와 링크 설계가 거의 모든 평면 물체를 안정적으로 잡을 수 있음을 보였다고 함.
- 활용: 문제 1·4(평면 물체에 대한 파지 가능성 이론). 팀이 손가락 한 마디 안에 들어갈 단 수(n)를 정할 때 참고.

### 1-4. J. Huang, J. Shen, Y. Zheng, Z. Song, "Fractal Gripper: Adaptive manipulator with mode switching," arXiv:2402.16057, 2024.
- 링크: https://arxiv.org/abs/2402.16057
- 요약: 프랙탈 바이스를 3D 공간 3지 그리퍼로 확장. 단 수 n=2(관절 7개)로 줄였는데, 단이 늘수록 부품이 작아져 강도가 떨어지기 때문이라고 명시. 원래의 도브테일 홈을 **T-slot**으로 바꾸고 가장자리에 이탈 방지 구조를 두었으며, 각 T-slot 사이에 **스프링(롤핀으로 끝단 고정)** 을 넣어 부채꼴 요소를 자동 복귀시킨다. 부품을 반으로 나눠 나사/너트로 조립(half-and-half design), 접촉면에 PDMS층. PLA(충전율 60–100%) + 레진으로 FDM 출력, 총 445 g. 스크류 구동의 자체 잠금(self-locking)으로 정전 시에도 파지 유지.
- 활용: 문제 1(3지 공간 그리퍼 사례), 문제 2(T-slot + 코일 스프링 복귀 구현 상세), 문제 3(PLA FDM으로 arc-slide 구조를 실제로 만든 사례, half-and-half 분할 조립 → 슬라이드 홈을 적층 방향과 무관하게 출력하는 방법).

### 1-5. J. Huang, J. Shen, Y. Zheng, Y. Guo, Z. Song, "A fractal gripper with switchable mode for geometry adaptive manipulation," Scientific Reports, vol. 15, art. 14657, 2025. DOI: 10.1038/s41598-025-98752-z
- 링크: https://doi.org/10.1038/s41598-025-98752-z (Crossref 메타데이터로 확인)
- 요약: 1-4의 저널 게재 버전. 프랙탈 기하와 지렛대 원리를 결합하고, 파지(grasping)/집기(gripping) 모드 전환을 지원. 나무형(tree-like) 프랙탈 구조로 수동 적응성을 얻는다.
- 활용: 문제 1. 인용 시 arXiv판 대신 이 저널판을 인용하는 것이 좋음.

### 1-6. Y. Tanaka, Y. Shirai, Z. Lacey, X. Lin, J. Liu, D. W. Hong, "An Under-Actuated Whippletree Mechanism Gripper based on Multi-Objective Design Optimization with Auto-Tuned Weights," IEEE/RSJ IROS 2021, pp. 6139–6146. (arXiv:2110.00083)
- 링크: https://arxiv.org/abs/2110.00083
- 요약: 벽 등반 로봇용 강체 저구동 2지 그리퍼(GOAT). 휘플트리가 한 액추에이터 힘을 두 출력 링크에 균등 분배하여, 한쪽이 먼저 닿아도 나머지가 계속 안으로 움직여 비중심·불규칙 물체에 적응. 기구학 성능과 파지력을 묶은 다목적 최적화로 링크 치수를 결정.
- 활용: 문제 1(강체 휘플트리 그리퍼), 문제 4(휘플트리 링크 비율 → 접촉력 분배를 수식으로 최적화하는 방법론 참고).

### 1-7. M. T. Leddy, A. M. Dollar, "The Yale MyoAdapt Hand: A Highly Functional and Adaptive Single Actuator Prosthesis," IEEE Transactions on Medical Robotics and Bionics, vol. 4, pp. 807–820, 2022.
- 링크: https://www.eng.yale.edu/grablab/pubs/Leddy_TMRB2022.pdf
- 요약: 단일 액추에이터 의수. 세 개의 바(bar)로 된 "coalesced whiffletree" 차동기구로 검지-중지 쌍과 약지-소지 쌍에 텐던 힘을 나눠 **손가락 사이(inter-finger) 수동 적응**을 구현(한 텐던으로 8 DOF). 휘플트리를 잠그는 기구로 파워 그립 ↔ 3점(tripod) 그립을 전환.
- 활용: 문제 1(멀티핑거 핸드에 휘플트리를 넣은 사례 — 단, 손가락 간 힘 분배 용도), 문제 5(액추에이터 1개로 다지 핸드 구동). 팀은 "손가락 사이 휘플트리(구동 분배)" + "손가락 표면 휘플트리(접촉 분배)" 이중 구조를 고려할 수 있음.

### 1-8. J. S. Cuellar, G. Smit, A. A. Zadpoor, P. Breedveld, "Ten guidelines for the design of non-assembly mechanisms: The case of 3D-printed prosthetic hands," Proc. IMechE Part H: J. Engineering in Medicine, vol. 232, no. 9, pp. 962–971, 2018. DOI: 10.1177/0954411918794734
- 링크: https://pmc.ncbi.nlm.nih.gov/articles/PMC6151958 (오픈 액세스)
- 요약: 저가 FDM 프린터(Ultimaker 3, PLA, 층 0.2 mm)로 **조립 없이 한 번에 출력되는** 의수 핸드. 네 손가락이 2단 **휘플트리**로 연결되어 손가락 간 적응 파지를 하며, 손가락 뿌리의 **반원형 판스프링(출력품)** 이 힘 전달과 중립 복귀를 동시에 담당. 휘플트리 연결부는 일부러 큰 유격으로 출력하고 곡면 형상이 하중을 받으면 스스로 정렬(self-align)되게 설계. 130 g, 재료비 약 10달러.
- 활용: 문제 1(FDM으로 만든 휘플트리 다지 핸드의 실례), 문제 2(출력 판스프링 복귀), 문제 3(아래 3-1 지침 참고).
### 1-9. V. van Parijs, J. Nijssen, R. van Ostayen, "Whiffletree based supports for self-adjustable hydrostatic bearings," Advances in Mechanical Engineering, vol. 13, no. 12, 2021. DOI: 10.1177/16878140211055573
- 링크: https://doi.org/10.1177/16878140211055573 (Crossref 메타데이터로 확인, 1-4 논문의 참고문헌 [53])
- 요약: 곡률이 일정하지 않은 상대면에 맞추기 위해 여러 패드를 **대칭 휘플트리**로 지지하는 유정압 베어링. 2D 준정적 모델로 기구정역학·경로 추종 거동을 해석하고, **각 관절의 회전·수직·전단 강성과 패드 배치에 대한 설계 지침**을 제시.
- 활용: 문제 1(그리퍼가 아닌 분야의 휘플트리 패드 설계 이론 — 표면 추종 휘플트리를 정량 모델링한 드문 문헌), 문제 2(관절 회전 강성(=복원 스프링)이 휘플트리의 형상 추종 능력을 얼마나 떨어뜨리는지 계산하는 틀).

---

## 문제 2. 소형 수동 적응 접촉 요소의 자동 복귀(self-reset) / 자동 센터링

> 1-1(Kunze 특허: 스프링·자석 복귀), 1-2(Fractal Hand-II: 플렉서 관절 자체 복원, 강성↑ → 복귀↑ but 힘 분배 비대칭↑), 1-4(T-slot 사이 코일 스프링), 1-8(출력 반원형 판스프링)도 이 문제의 직접 근거임.

### 2-1. A. T. Asbeck, S. Kim, M. R. Cutkosky, W. R. Provancher, M. Lanzetta, "Scaling Hard Vertical Surfaces with Compliant Microspine Arrays," International Journal of Robotics Research, vol. 25, no. 12, pp. 1165–1179, 2006. DOI: 10.1177/0278364906072511
- 링크: https://mech.utah.edu/files/2012/01/asbeck2006-IJRR-Scaling_Hard_Vertical_Surfaces_with_Compliant_Microspine_Arrays.pdf
- 요약: 벽 등반 로봇 SpinybotII의 발가락마다 수십 개의 미세 가시(spine)를 **각각 독립된 다절 탄성 서스펜션(경질/연질 우레탄 플렉서, SDM 공정)** 에 달아, 각 가시가 표면 요철에 따로 걸리고 하중을 나눠 갖게 함. 서스펜션 강성 설계 규칙 제시: 요소 수 n이 늘면 요소당 강성은 1/n로 줄여야 전체 강성이 유지됨. **복원 강성이 크면 미끄러진 요소가 빨리 원위치하지만, 너무 크면 접촉을 밀어내는 트레이드오프**를 명시. 한 요소가 먼저 걸려 과부하되면 플렉서가 파손된 사례도 보고.
- 활용: 문제 2(분산 접촉 요소 하나하나에 탄성 복원을 주는 설계의 대표 선행연구 — 휘플트리 각 단에 넣을 복원 스프링 강성 선정 논리로 그대로 차용 가능), 문제 4(다수 요소 간 하중 분담).

### 2-2. S. B. Backus, A. M. Dollar, "An Adaptive Three-Fingered Prismatic Gripper With Passive Rotational Joints," IEEE Robotics and Automation Letters, vol. 1, no. 2, pp. 668–675, 2016. DOI: 10.1109/LRA.2016.2516506
- 링크: https://www.eng.yale.edu/grablab/pubs/Backus_RAL2016.pdf
- 요약: 1모터 3지 그리퍼. 각 손가락 패드가 **약한 복원 스프링이 달린 수동 회전관절**에 붙어 있어, 접촉 전에는 정면을 향하도록 센터링되고 접촉 후에는 물체 국부 곡률에 접하도록 회전 → 접촉면적 증가로 지지 가능한 전단력 증가. 복원용으로 치과 교정용 고무줄·쇼크코드를 쓰고, **스프링 강성은 베어링의 정지마찰(stiction)을 이길 만큼만** 선택했다고 명시. 무거운 물체(망치)는 손바닥/손가락 뿌리에 닿지 않으면 들어올릴 때 미끄러짐.
- 활용: 문제 2(복원 스프링 강성 하한 = 관절 마찰 토크라는 실용 설계 규칙. arc-slide는 마찰이 크므로 복원 토크 > 슬라이드 마찰 토크를 반드시 확인해야 함), 문제 4(손바닥 접촉의 중요성).

### 2-3. M. Jiang, Z. Zhou, N. Gravish, "Flexoskeleton Printing Enables Versatile Fabrication of Hybrid Soft and Rigid Robots," Soft Robotics, 2020. DOI: 10.1089/soro.2019.0156 (arXiv:1911.06897)
- 링크: https://arxiv.org/abs/1911.06897
- 요약: 일반 FDM 프린터로 가열된 열가소성 필름(PC 등) 위에 PLA/ABS를 직접 출력해, 필름이 유연 힌지가 되고 출력물이 강체 링크가 되는 "플렉소스켈레톤" 공정. 출력 층간 접합에 의존하는 일반 출력 플렉서보다 **피로 수명이 크게 향상**된다고 보고하고, 표준 요소 라이브러리를 시험.
- 활용: 문제 2·3(휘플트리 소형 단을 핀 대신 필름 힌지로 만들고 필름 굽힘 강성을 복원 스프링으로 활용하는 대안. 단, 팀은 arc-slide 구조를 유지해야 하므로 "복원용 보조 플렉서"로만 쓰는 방식이 적합).

### 2-4. L. L. Howell, *Compliant Mechanisms*, Wiley-Interscience, 2001. ISBN 978-0-471-38478-6
- 링크: https://www.wiley-vch.de/en/areas-interest/engineering/compliant-mechanisms-978-0-471-38478-6
- 요약: 유연 기구(compliant mechanism) 설계의 표준 교과서. 선형 보 이론과 **의사강체모델(pseudo-rigid-body model, PRBM)** 로 플렉서 힌지를 "핀 관절 + 비틀림 스프링"으로 근사해 복원 토크와 최대 응력을 계산하는 방법을 제공.
- 활용: 문제 2(휘플트리 각 단의 출력 플렉서 복원 스프링 강성/응력 계산 — 예: 판스프링 길이·두께에서 복원 토크와 굽힘 응력 산출 → 3-2의 PLA 피로한도와 비교).

### 2-5. J. McWilliams, Y. Yuan, J. Friedman, C. Sung, "Push-On Push-Off: A Compliant Bistable Gripper with Mechanical Sensing and Actuation," IEEE RoboSoft 2021, pp. 622–629.
- 링크: https://dblp1.uni-trier.de/rec/conf/robosoft/McWilliamsYFS21.html , https://repository.upenn.edu/meam_papers/307
- 요약: 전자장치 없이 접촉만으로 동작하는 유연 쌍안정 그리퍼. 물체에 누르면 스냅되어 닫히고, **손끝을 바닥에 누르면 반대 방향으로 스냅되어 열림(환경 기반 리셋)**. 동역학 모델과 최적 설계 제시.
- 활용: 문제 2(환경 기반 리셋 — 예를 들어 물체를 놓은 뒤 평평한 지그/테이블 면에 손가락을 한 번 눌러 모든 휘플트리 요소를 중립으로 "다림질"하는 리셋 동작의 근거로 사용 가능).

---

## 문제 3. 소형 3D 프린팅(FDM) 기구의 강도

### 3-1. Cuellar et al., "Ten guidelines for the design of non-assembly mechanisms," 2018 (서지사항은 1-8 참고)
- 링크: https://pmc.ncbi.nlm.nih.gov/articles/PMC6151958
- 핵심 지침(요약): ① 움직이는 몸체 사이 최소 0.5 mm 간극 ② 움직이는 접촉면은 서포트가 닿지 않게 배치 ③ 서포트 제거용 개구부(내부 간극 ~1 mm) ④ 힌지·스프링을 출력물에 일체화 ⑤ 정밀해야 할 곡면(힌지면)은 빌드판과 평행하게 ⑥ 프리텐션/구동력으로 유격 제거, 하중 시 스스로 정렬되는 곡면 연결 ⑦ 유격이 허용 안 되면 유연 접촉면으로 대체 ⑧ 하중부는 충분한 단면, 둥근 모서리 ⑨ 고응력부 충전율 70–100% ⑩ **중요 단면을 주 하중 방향과 정렬(손을 옆으로 눕혀 출력)**.
- 활용: 문제 3(반원 arc-slide를 print-in-place로 만들 때 간극 0.5 mm 이상, arc 곡면은 빌드판과 평행 = 회전축을 Z축과 평행하게 출력 → arc 곡선이 XY 평면에 놓여 정밀도와 층간 강도 모두 유리).

### 3-2. O. H. Ezeh, L. Susmel, "Fatigue strength of additively manufactured polylactide (PLA): effect of raster angle and non-zero mean stresses," International Journal of Fatigue, vol. 126, pp. 319–326, 2019. DOI: 10.1016/j.ijfatigue.2019.05.014
- 링크: https://eprints.whiterose.ac.uk/id/eprint/146276/ (accepted manuscript)
- 요약: 빌드판에 눕혀 출력한 FFF PLA의 피로강도를 대량 시험 + 문헌 데이터 재분석. 결론: (i) 래스터 각도(면내 출력 방향) 영향은 무시 가능 (ii) 평균응력 효과는 사이클 최대응력 기준으로 평가하면 됨 (iii) 시험이 없으면 **역기울기 k=5.5, 2×10⁶ 사이클 피로한도 = UTS의 10%** 인 통합 설계 곡선(생존확률 90%) 사용 가능.
- 활용: 문제 3(PLA 출력 플렉서/스프링의 허용응력 설계 기준. 예: UTS≈50 MPa면 장수명 반복 굽힘 응력은 ~5 MPa 이하로 설계). 단, Z방향(층간) 하중은 이 결론의 범위 밖임에 유의.

### 3-3. R. F. Martins, R. Branco, M. Martins, W. Macek, Z. Marciniak, R. Silva, D. Trindade, C. Moura, M. Franco, C. Malça, "Mechanical Properties of Additively Manufactured Polymeric Materials—PLA and PETG—For Biomechanical Applications," Polymers, vol. 16, no. 13, art. 1868, 2024. DOI: 10.3390/polym16131868
- 링크: https://www.mdpi.com/2073-4360/16/13/1868
- 요약: 같은 조건의 FFF PLA와 PETG 비교. 인장강도(XY) PLA 54.9 MPa vs PETG 32.9 MPa, 탄성계수 PLA ~2350 MPa vs PETG ~1200 MPa, 파단변형률 PLA ~4.3% vs PETG ~6.5%. ±45° 출력 시편 S-N 시험(R=0.2)에서 **같은 수명에서 PLA가 더 높은 응력을 견딤(피로강도 PLA 우위)**, PETG는 S-N 곡선이 더 가파르고 기공률도 더 높음(12% vs 9.3%).
- 활용: 문제 3(PLA vs PETG 선택 근거. 응력 제어형 강성 부품(arc 세그먼트, 링크)은 PLA가 유리. 단 PETG는 연성이 커서 충격·스냅핏·과변형 플렉서에 유리할 수 있음 — 피로 결과는 "응력 기준"이므로, 변위 제어형 플렉서는 탄성계수가 낮은 PETG가 같은 변위에서 응력이 절반 정도라는 점도 함께 계산할 것).

### 3-4. V. E. Kuznetsov, A. N. Solonin, O. D. Urzhumtsev, R. Schilling, A. G. Tavitov, "Strength of PLA Components Fabricated with Fused Deposition Technology Using a Desktop 3D Printer as a Function of Geometrical Parameters of the Process," Polymers, vol. 10, no. 3, art. 313, 2018. DOI: 10.3390/polym10030313
- 링크: https://www.mdpi.com/2073-4360/10/3/313
- 요약: 데스크톱 FDM PLA의 **층간(interlayer) 강도**를 노즐 지름/층 높이 비(N/L)로 정리. 층 높이를 최소→최대로 올리면 강도가 약 3.5배 감소(예: 0.4 mm 노즐, 0.4 mm 층 = 17.5 MPa vs 0.06 mm 층 = 67.8 MPa). N/L≈1.6 근처에서 층간 파단 → 벌크 파단으로 전환. 권장: N/L 2–4 = 기능 부품 최적, >4 = 핵심 부품.
- 활용: 문제 3(작은 arc 세그먼트·핀 보스처럼 층간 하중이 걸리는 부위는 0.4 mm 노즐 기준 층 높이 0.1–0.15 mm 사용 근거).

### 3-5. S.-H. Ahn, M. Montero, D. Odell, S. Roundy, P. K. Wright, "Anisotropic material properties of fused deposition modeling ABS," Rapid Prototyping Journal, vol. 8, no. 4, pp. 248–257, 2002. DOI: 10.1108/13552540210441166
- 링크: https://iss.mech.utah.edu/wp-content/uploads/sites/103/2012/10/Ahn-Anisotropic_material-2002.pdf
- 요약: FDM 이방성 연구의 고전. 래스터 방향, 에어갭, 비드 폭 등을 실험계획법으로 바꿔가며 시험해, FDM 부품 인장강도가 사출 ABS의 약 65–72%, 압축강도 80–90% 수준이며 래스터 방향과 에어갭이 강도를 크게 좌우함을 보임. 하중 방향을 래스터 방향과 맞추라는 설계 규칙을 제시.
- 활용: 문제 3(출력 방향 결정의 근거 문헌. 손가락 링크는 굽힘 인장면이 필라멘트 방향과 나란하도록 눕혀 출력).

### 3-6. X. Wei, Y. Tian, A. Joneja, "A study on revolute joints in 3D-printed non-assembly mechanisms," Rapid Prototyping Journal, vol. 22, no. 6, pp. 901–933, 2016. DOI: 10.1108/RPJ-10-2014-0146
- 링크: https://www.emerald.com/insight/content/doi/10.1108/RPJ-10-2014-0146/full/html
- 요약: print-in-place 회전관절은 필요 간극 때문에 덜컹거림(유격)이 생겨 동특성이 나빠짐. 원통형·드럼형 저널 대신 **웜(worm) 형상 저널**을 제안하고 형상 최적화 방법을 제시, 시뮬레이션과 FDM 시제품에서 성능 향상 확인. 단, 관절 축 방향으로 출력해야 하는 제약.
- 활용: 문제 3(핀 관절 vs arc-slide: print-in-place 핀은 간극 유격이 본질적 문제. arc-slide도 같은 원리로 "볼록한(crowned) 슬라이드 단면"을 쓰면 유격·걸림을 줄일 수 있다는 아이디어 근거).

### 3-7. M. R. Khosravani, H. Sadeghian, M. R. Ayatollahi, T. Reinicke, "On the Pin-Bearing Strength of Additively Manufactured Polymer Parts," Polymers, vol. 15, no. 7, art. 1660, 2023. DOI: 10.3390/polym15071660
- 링크: https://mdpi.com/2073-4360/15/7/1660
- 요약: FDM PLA/ABS 핀 하중 구멍(double-shear)의 지압강도를 폭/구멍지름(W/D), 끝단거리/구멍지름(e/D) 비율별로 시험. 비율이 클수록 지압강도 증가, **e/D ≥ 3에서 경고 없는 인장·쪼개짐 파괴 대신 지압(bearing) 파괴**로 전환. 100% 충전에서도 필라멘트 사이 미세 공극이 존재하고 구멍 위쪽 래스터가 하중 대부분을 부담.
- 활용: 문제 3(핀 관절을 쓸 경우 구멍 중심에서 가장자리까지 ≥ 3D, 폭 ≥ 3–4D 확보 규칙. 금속 핀 + 출력 보스 조합 설계 시 바로 적용). (주의: 논문 본문과 표 수치 일부 불일치가 있어 수치는 원문 표 확인 권장)


---

## 문제 4. 분산(다점) 접촉 파지: 접촉점 수와 필요 파지력, form/force closure, 손바닥 지지 파워 그립, 무거운 물체

> 먼저 짚어둘 물리: 순수 쿨롱 마찰 "집기(pinch)"에서는 무게 W를 마찰로만 버틸 때 필요한 총 수직력 ΣN ≥ W/μ 이고, **접촉점을 늘린다고 이 총합 자체가 줄지는 않는다.** 접촉점 증가의 실제 이득은 ① 각 접촉의 압력(=파손 위험)을 낮춤(감자칩·연질 물체) ② 접촉 법선이 물체 아래쪽을 받치도록 감싸면(enveloping, 손바닥 지지) 무게를 마찰이 아니라 **수직항력으로 직접** 지지 → 필요한 쥐는 힘이 급감(form closure/caging에 접근) ③ 한 점이 미끄러져도 나머지가 버팀(강건성) ④ 접촉 면적이 넓어져 비틀림 마찰·모멘트 저항 증가. 아래 문헌들이 이 각 항목의 근거다.

### 4-1. E. Rimon, J. W. Burdick, *The Mechanics of Robot Grasping*, Cambridge University Press, 2019. ISBN 978-1-108-42790-6
- 링크: https://www.cambridge.org/core/product/identifier/9781108552011/type/book
- 요약: 마찰 강체 파지, 최소 고정(immobilizing) 파지, 파지 품질 함수, 중력하 손 지지 자세(hand-supported stances), 케이징, 손 기구 컴플라이언스까지 다루는 대학원 교재. Fractal Hand 저자(Burdick)의 책이므로 Fractal Hand 논문들의 이론적 배경과 직결.
- 활용: 문제 4(form/force closure, 접촉 수와 고정 조건의 정식 정의). 보고서 이론 파트의 1차 인용원.

### 4-2. X. Markenscoff, L. Ni, C. H. Papadimitriou, "The Geometry of Grasping," International Journal of Robotics Research, vol. 9, no. 1, pp. 61–74, 1990. DOI: 10.1177/027836499000900102
- 링크: https://journals.sagepub.com/doi/ref/10.1177/027836499000900102
- 요약: 무마찰 접촉으로 form closure를 얻는 데 필요한 손가락 수의 상한을 증명. 원을 제외한 임의의 구분적으로 매끄러운 평면 물체는 **4점**으로, 회전대칭이 없는 3D 물체는 **7점**으로 form closure 가능(마찰이 있으면 더 적은 수로 가능).
- 활용: 문제 4(프랙탈 패드가 손가락·손바닥 전체에 많은 접촉점을 만들어 마찰 없이도 기하학적 구속(form closure)에 접근할 수 있다는 정량적 근거. "다지 핸드 + 손바닥 프랙탈 패드" 구성이 7점 이상을 쉽게 확보함을 주장 가능).

### 4-3. A. Bicchi, V. Kumar, "Robotic Grasping and Contact: A Review," IEEE ICRA 2000, pp. 348–353. DOI: 10.1109/ROBOT.2000.844081
- 링크: https://www.centropiaggio.unipi.it/sites/default/files/surveys-icra00.pdf
- 요약: 20년간의 파지 이론(form/force closure, 접촉 모델, 컴플라이언스, 파지 합성)을 정리한 고전 리뷰. 위치 오차에 강건한 파지 합성과 다루기 쉬운 접촉 컴플라이언스 모델이 핵심 미해결 과제라고 지적.
- 활용: 문제 4(용어·개념 정리용 리뷰 인용), 문제 5(수동 컴플라이언스로 위치 오차를 흡수하는 설계의 동기).

### 4-4. J. Kerr, B. Roth, "Analysis of Multifingered Hands," International Journal of Robotics Research, vol. 4, no. 4, pp. 3–17, 1986. DOI: 10.1177/027836498600400401
- 링크: https://scilit.com/publications/1ec1946746ded46adaca122a7958ef8c
- 요약: 다지 파지의 접촉력을 물체를 움직이는 성분과 내부력(internal force) 성분으로 분해하고, 마찰원뿔·관절토크 한계 안에서 최적 내부력을 선형계획으로 구하는 방법을 제시.
- 활용: 문제 4(휘플트리가 "수동적으로" 접촉력을 균등 분배한다는 주장을 내부력 최적화 관점에서 설명하는 이론 근거).

### 4-5. J. C. Trinkle, J. M. Abel, R. P. Paul, "An Investigation of Frictionless Enveloping Grasping in the Plane," International Journal of Robotics Research, vol. 7, no. 3, pp. 33–51, 1988.
- 링크: https://www.cs.rpi.edu/~trink/publications.html
- 요약: 손바닥 + 2개 힌지 손가락의 평면 핸드로 **무마찰 감싸기(enveloping) 파지**를 분석. 물체를 지지면에서 들어올려 손바닥에 닿게 하는 단계까지 포함한 계획/시뮬레이터 개발.
- 활용: 문제 4(손바닥 지지 파워 그립의 고전 근거. 손바닥에도 프랙탈 패드를 두는 설계의 정당화 — 무거운 물체는 손바닥 접촉으로 무게를 수직항력으로 받게).

### 4-6. G. A. Kragten, J. L. Herder, "The ability of underactuated hands to grasp and hold objects," Mechanism and Machine Theory, vol. 45, no. 3, pp. 408–425, 2010. DOI: 10.1016/j.mechmachtheory.2009.10.002
- 링크: https://repository.tudelft.nl/record/uuid:a16b605b-0a8b-4d36-98e9-9bf6c6b90e92
- 요약: 저구동 핸드가 물체를 "잡을 수 있는지"와 외란 하에서 "유지할 수 있는지"를 평가하는 모델 제시. 같은 그룹이 이를 측정하는 벤치마크 시험도 제안(Mechanical Sciences, 2010). Delft Hand 2의 손가락 치수가 이 모델로 결정됨.
- 활용: 문제 4·5(무거운 물체 유지 능력 평가 방법 — 팀 그리퍼의 당겨 빼기(pull-out) 시험 설계 시 참고).

### 4-7. E. W. Hawkes, H. Jiang, D. L. Christensen, A. K. Han, M. R. Cutkosky, "Grasping Without Squeezing: Design and Modeling of Shear-Activated Grippers," IEEE Transactions on Robotics, vol. 34, no. 2, pp. 303–316, 2018. DOI: 10.1109/TRO.2017.2776312
- 링크: https://escholarship.org/content/qt24t5b9vm/qt24t5b9vm.pdf
- 요약: 게코 건식 접착 패드를 전단 하중으로 켜는 그리퍼군. 크고 변형되기 쉬운·섬세한 물체를 **누르지 않고(squeezing 없이)** 잡으며, 여러 패드에 하중을 고르게 나누는 하중 분배(load-sharing) 기구가 성능의 핵심. 2019 IEEE T-RO King-Sun Fu 최우수 논문상.
- 활용: 문제 4(하중 분배 기구가 없으면 일부 패드만 과부하되어 전체 성능이 떨어진다는 모델 — 휘플트리 패드의 존재 이유와 같은 논리), 문제 1(분배 기구 = 휘플트리 계열).

### 4-8. H. Jiang, E. W. Hawkes, C. Fuller, M. A. Estrada, S. A. Suresh, N. Abcouwer, A. K. Han, S. Wang, C. J. Ploch, A. Parness, M. R. Cutkosky, "A robotic device using gecko-inspired adhesives can grasp and manipulate large objects in microgravity," Science Robotics, vol. 2, no. 7, eaan4545, 2017. DOI: 10.1126/scirobotics.aan4545
- 링크: https://doi.org/10.1126/scirobotics.aan4545 (Crossref 메타데이터로 확인)
- 요약: 게코 접착 패드 여러 장과 **패드 간 하중 분배 시스템**으로 최대 약 1 m급 평면·곡면 물체를 미세중력에서 잡고 놓음(ISS 시험 포함).
- 활용: 문제 4(다수 접촉 요소 + 수동 하중 분배의 효과를 보여주는 고임팩트 사례).

### 4-9. R. Maruyama, T. Watanabe, M. Uchida, "Delicate Grasping by Robotic Gripper with Incompressible Fluid-based Deformable Fingertips," IEEE/RSJ IROS 2013. (쪽수 미확인)
- 링크: https://zkks.w3.kanazawa-u.ac.jp/papers/IROS2013.pdf
- 요약: 비압축성 유체를 고무로 감싼 손끝으로 물체 형상에 맞춰 **균일한 접촉 압력**을 만들고, 접촉 압력을 파단 압력 이하(안전계수 0.5)로 제어해 **감자칩(1.89 g)을 5회 모두 깨뜨리지 않고 파지**. 두부 같은 연성 물체는 완전 파단 전 "초기 파괴" 신호를 이용.
- 활용: 문제 4(감자칩 과제의 직접 선행연구. 핵심은 "최대 접촉 압력" 제어 — 프랙탈 패드도 접촉점을 많이 만들어 압력을 분산하고, 모터 전류로 총 힘을 제한하면 같은 원리를 달성할 수 있음. 패드 끝단은 둥근 팁으로 국부 응력집중을 피할 것).

### 4-10. S. Shang, M. Seo, Y. Zhu, L. Chin, "FORTE: Tactile Force and Slip Sensing on Compliant Fingers for Delicate Manipulation," arXiv:2506.18960, 2025 (UT Austin 연구실 페이지에 IEEE RA-L 2026 게재로 표기)
- 링크: https://arxiv.org/abs/2506.18960 , https://rpl.cs.utexas.edu/publications/2026/03/01/shang-ral26-forte/
- 요약: 3D 프린팅 핀레이 손가락 내부 공기 채널을 압력센서로 써서 0–8 N 힘을 평균 0.2 N 오차로 추정하고 100 ms 안에 미끄럼 감지. 감자칩 등 31개 물체 단일 시도 파지 성공률 91.9%.
- 활용: 문제 4(감자칩처럼 파단력이 수 N 수준인 물체는 기구적 분산만으로 부족할 수 있으니, 모터 전류나 간단한 힘 센싱으로 파지력 상한을 두는 제어를 병행할 근거). ※ 손가락 구조를 대체하자는 것이 아니라 "힘 제한 제어"의 근거로만 인용.

> 교차 참고: 2-2(Backus & Dollar) — 손바닥/손가락 뿌리 접촉이 없으면 무거운 물체(망치)가 들어올릴 때 미끄러짐. 1-4(Huang et al.) — 프랙탈 다점 접촉이 국부 응력을 낮춰 손상을 방지.

---

## 문제 5. 적은 액추에이터의 저구동/적응형 핸드, 환경 활용 파지

### 5-1. L. Birglen, T. Laliberté, C. Gosselin, *Underactuated Robotic Hands*, Springer Tracts in Advanced Robotics, vol. 40, Springer, 2008. DOI: 10.1007/978-3-540-77459-4
- 링크: https://link.springer.com/10.1007/978-3-540-77459-4
- 요약: 저구동 손가락의 기구정역학(kinetostatic) 해석, 파지 안정성, **손가락이 물체를 밀어내는 "ejection" 현상**, 손가락 사이 저구동(inter-finger underactuation), Laval 대학 핸드 설계를 다루는 표준 참고서(Laval 계열 링키지 핸드가 Robotiq 적응형 그리퍼의 학술적 배경).
- 활용: 문제 5(1–2개 모터로 2/3/4지 손가락을 구동하는 전달기구 설계), 문제 4(일부 마디가 음의 접촉력을 요구하면 물체가 튀어나가는 ejection 조건 → 프랙탈 패드가 각 마디의 유효 접촉점을 어디로 옮기는지 확인할 것).

### 5-2. T. Laliberté, C. M. Gosselin, "Simulation and design of underactuated mechanical hands," Mechanism and Machine Theory, 1998. DOI: 10.1016/S0094-114X(97)00020-7 (권·쪽수 UNVERIFIED)
- 링크: https://portal.mardi4nfdi.de/wiki/Publication:1401664
- 요약: 링키지 구동 저구동 손가락/핸드의 시뮬레이션 기반 설계 초기 논문. Laval 계열 적응형 핸드의 기초.
- 활용: 문제 5(Robotiq식 링키지 저구동 손가락의 원형 참고).

### 5-3. A. M. Dollar, R. D. Howe, "The Highly Adaptive SDM Hand: Design and Performance Evaluation," International Journal of Robotics Research, vol. 29, no. 5, pp. 585–597, 2010. DOI: 10.1177/0278364909360852
- 링크: https://dblp1.uni-trier.de/rec/journals/ijrr/DollarH10.html
- 요약: SDM(형상 적층 제조)으로 만든 폴리머 4지 저구동 핸드. **액추에이터 1개**로 다양한 크기·형상·질량의 물체를 잡고, 큰 위치 오차에도 신뢰성 있게 파지(단일 오버헤드 카메라 영상만으로 파지 실험). 관절이 탄성 플렉서라 접촉 후 수동 적응하고 스스로 복귀.
- 활용: 문제 5(1모터 4지 핸드 구조의 정석), 문제 2(엘라스토머 플렉서 관절의 자체 복귀).

### 5-4. R. R. Ma, A. M. Dollar, "Yale OpenHand Project: Optimizing Open-Source Hand Designs for Ease of Fabrication and Adoption," IEEE Robotics & Automation Magazine, vol. 24, no. 1, pp. 32–40, 2017. DOI: 10.1109/MRA.2016.2639034
- 링크: https://www.eng.yale.edu/grablab/pubs/Ma_RAM2017.pdf
- 요약: 3D 프린팅 + 우레탄 주조 플렉서 관절 + 텐던 구동의 저가 오픈소스 저구동 핸드 라이브러리. 제작 용이성과 보급을 위한 설계 최적화 과정을 정리.
- 활용: 문제 5(대회용 빠른 시제품 플랫폼 — 오픈소스 손가락 프레임에 프랙탈 패드를 얹는 방식으로 개발 기간 단축 가능), 문제 3(출력 부품 설계 경험).

### 5-5. L. U. Odhner, L. P. Jentoft, M. R. Claffee, N. Corson, Y. Tenzer, R. R. Ma, M. Buehler, R. Kohout, R. D. Howe, A. M. Dollar, "A compliant, underactuated hand for robust manipulation," International Journal of Robotics Research, 2014 (arXiv:1301.4394; 권·쪽수 미확인)
- 링크: https://arxiv.org/abs/1301.4394
- 요약: 액추에이터 5개의 i-HY 핸드. 손가락의 기구적 컴플라이언스만으로 **강한 파워 그립과 낮은 강성의 손끝 집기**를 모두 수행하고, 다양한 파지와 손 안 조작을 시연.
- 활용: 문제 5(파워 그립 ↔ 정밀 집기 겸용 설계 — 감자칩(정밀)과 무거운 물체(파워)를 한 손으로 처리하는 대회 과제와 같은 요구).

### 5-6. C. Eppner, R. Deimel, J. Álvarez-Ruiz, M. Maertens, O. Brock, "Exploitation of environmental constraints in human and robotic grasping," International Journal of Robotics Research, vol. 34, no. 7, pp. 1021–1038, 2015. DOI: 10.1177/0278364914559753
- 링크: https://depositonce.tu-berlin.de//handle/11303/6844
- 요약: 사람과 로봇 모두 테이블·벽 같은 **환경 구속을 차례로 활용**해 불확실성을 줄이며 파지함을 실험으로 보이고, 이런 활용 능력을 기구 자체에 내장한 로봇 손 설계가 가능함을 주장.
- 활용: 문제 5(케이블 하네스·얇은 물체를 테이블에 대고 미끄러뜨려 잡는 전략), 문제 2(환경을 이용한 패드 리셋 동작과 같은 철학).

### 5-7. D. Yoon, K. Kim, "Fully Passive Robotic Finger for Human-Inspired Adaptive Grasping in Environmental Constraints," IEEE/ASME Transactions on Mechatronics, vol. 27, no. 5, pp. 3841–3852, Oct. 2022.
- 링크: https://march.postech.ac.kr/new-publication-2/ (POSTECH MARCH 연구실 논문 목록). 권·호·쪽은 arXiv:2510.22738 참고문헌 [15]에서 확인. DOI는 직접 확인하지 못함.
- 요약: Hart 링키지 + 평행사변형 기구로 손끝이 수직 병진(바닥 방향 컴플라이언스)하고 **집기(pinching) ↔ 퍼올리기(scooping) 자세 전환**을 하는 손가락. 두 자유도가 **완전 수동**이어서 미지 물체나 테이블 같은 환경 구속에 스스로 적응. 2지 그리퍼 시제품으로 시연.
- 활용: 문제 5·6(심사위원 김기훈 교수 논문. 바닥의 얇은 물체·칩·케이블을 테이블에 대고 퍼올리는 환경 활용 파지의 직접 근거. 프랙탈 패드 손가락의 끝마디에 이 "수동 수직 컴플라이언스"를 결합하는 아이디어로 발전 가능).

### 5-8. A. Laron, E. Sne, Y. Perets, A. Sintov, "Print-N-Grip: A Disposable, Compliant, Scalable and One-Shot 3D-Printed Multi-Fingered Robotic Hand," arXiv:2401.16463, 2024.
- 링크: https://arxiv.org/abs/2401.16463
- 요약: TPU로 한 번에 출력(텐던까지 띠 형태로 일체 출력)하는 텐던 저구동 핸드. 손가락 수(2/3/4지)와 크기를 CAD에서 바로 바꿔 출력 가능하며 내구성 실험 포함.
- 활용: 문제 5(같은 설계를 2/3/4지로 확장하는 모듈형 접근 — 팀의 "손가락 수와 무관한 프랙탈 패드 모듈" 컨셉과 일치), 문제 3(일체 출력).

> 교차 참고: 1-7(Leddy & Dollar, 휘플트리 1모터 의수), 1-8(Cuellar et al., 휘플트리 FDM 의수), 2-2(Backus & Dollar, 1모터 3지 + 수동 회전 패드).

---

## 문제 6. 심사위원 관련 논문

### 6-1. 김기훈 (Keehoon Kim, POSTECH)
- **D. Yoon, K. Kim, "Fully Passive Robotic Finger for Human-Inspired Adaptive Grasping in Environmental Constraints," IEEE/ASME TMECH, 27(5):3841–3852, 2022** → 5-7 참고. 발표에서 "환경 구속 활용 + 수동 적응"이라는 공통 철학으로 연결하기 좋음.
- **M. B. Hong, S. J. Kim, Y. S. Ihn, G.-C. Jeong, K. Kim, "KULEX-Hand: An Underactuated Wearable Hand for Grasping Power Assistance," IEEE Transactions on Robotics, 2019. DOI: 10.1109/TRO.2018.2880121**
  - 링크: 김기훈 교수 CV (https://march.postech.ac.kr/wp-content/uploads/2024/02/CV_Prof_20240120.pdf) 의 논문 목록에서 확인. 본문은 열람하지 못함.
  - 요약: 파지력 보조용 저구동 착용형 핸드(제목·서지 기준).
  - 활용: 문제 5(저구동 기구로 파지력을 전달·분배하는 설계 관점).
- **G.-C. Jeong, Y. Kim, W. Choi, G. Gu, H.-J. Lee, M. B. Hong, K. Kim, "On the Design of a Novel Underactuated Robotic Finger Prosthesis for Partial Hand Amputation," IEEE ICORR 2019** (CV 목록에서 확인, 본문 미열람)
  - 활용: 문제 5(소형 저구동 손가락 설계).

### 6-2. 박용래 (Yong-Lae Park, SNU)
- **S. J. Yoon, M. Choi, B. Jeong, Y.-L. Park, "Elongatable Gripper Fingers With Integrated Stretchable Tactile Sensors for Underactuated Grasping and Dexterous Manipulation," IEEE Transactions on Robotics, vol. 38, no. 4, pp. 2179–2193, 2022. DOI: 10.1109/TRO.2022.3144949**
  - 링크: https://dblp.uni-trier.de/rec/journals/trob/YoonCJP22.html (Fractal Gripper 논문 1-4의 참고문헌 [27]에도 인용됨)
  - 요약: 길이를 늘이고 줄일 수 있는 링키지를 가진 저구동 손가락을 **길항(antagonistic) 텐던 쌍**으로 구동. 늘이면 작업공간 확대, 줄이면 정밀 파지. 손가락과 함께 늘어나는 초탄성 소프트 센서로 접촉 압력을 측정해 힘 피드백 제어.
  - 활용: 문제 2(길항 텐던/탄성 복원으로 수동 요소의 위치를 되돌리는 방식), 문제 4·5(접촉 압력 기반 섬세 파지 — 감자칩). 프랙탈 패드의 일부 요소에 간단한 압력 센서를 넣는 확장 아이디어로 연결 가능.
- 참고: 박용래 교수의 2023–2025년 그리퍼 관련 논문은 이번 검색에서 확인하지 못함(Google Scholar에서 추가 확인 권장).

### 6-3. 문형필 (Hyungpil Moon, SKKU)
- **D. J. Oh, Z. Y. Li, J. H. Kim, H. R. Choi, H. Moon, J. C. Koo, "A flexible self-recovery finger joint for a tendon-driven robot hand," Review of Scientific Instruments, vol. 91, no. 11, 115002, 2020. DOI: 10.1063/5.0020137**
  - 링크: https://pubs.aip.org/aip/rsi/article-abstract/91/11/115002/361848 (Crossref 메타데이터로 확인)
  - 요약: 탄성 인대(ligament)를 가진 생체모사 반구형 관절로 **전방향 복원(omnidirectional restoration)** 을 구현. 인대 설계로 파워 그립 ↔ 집기 전환. 충격·파지 시험에서 모든 방향의 수동 컴플라이언스와 원상태로의 안정적 복귀를 확인.
  - 활용: 문제 2(심사위원 본인의 "자기 복원(self-recovery) 관절" 연구 — 프랙탈 요소 복원 설계를 설명할 때 직접 연결할 수 있는 가장 좋은 인용).
- **F. Yumbla, E. Q. Yumbla, E. Mendoza, C. Lara, J. Pagalo, E. Terán, R. Algabri, M. Doh, T. Luong, H. Moon, "An Open-Source 3D Printed Three-Fingered Robotic Gripper for Adaptable and Effective Grasping," Biomimetics, vol. 10, no. 1, art. 26, 2025. DOI: 10.3390/biomimetics10010026**
  - 링크: https://pure.skku.edu/en/publications/an-open-source-3d-printed-three-fingered-robotic-gripper-for-adap/
  - 요약: PLA 강체부 + TPU 멤브레인 + 저항식 힘센서를 쓰는 저가 3D 프린팅 3지 적응형 그리퍼. 응력해석·시뮬레이션으로 설계 개선, PID 제어, 현지 조달 부품으로 유지보수 용이. 캔·연필 등 여러 파지 유형 시연.
  - 활용: 문제 3·5(FDM PLA로 만든 3지 그리퍼의 응력해석 기반 설계 사례 — 심사위원이 직접 관여한 "출력 그리퍼" 기준점).
