import sys
from car_llm.plan import propose, CHALLENGE

for sentence in ("去门口", "靠近瓶子到80厘米", CHALLENGE):
    plan, seconds = propose(sentence, sys.argv[1])
    print("Ollama", round(seconds,2), "s", plan.wire())
