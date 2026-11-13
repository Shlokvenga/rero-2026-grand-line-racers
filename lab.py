"""Your test bench. Edit this file as much as you like: it is never graded.

Part A (questions 7 to 12) asks you to measure YOUR bot. This shows how to drive it
by hand on open ground and how to read its sensors. Run it:  python lab.py
"""
import math

from island import DT, Bot, Track, team_id

print("Team id:", team_id())

# 1. Drive on open ground with no noise, so measurements repeat exactly.
bot = Bot(noise=False)          # starts at x=0, y=0, heading=0 (facing +x), standing still
for tick in range(200):         # 200 ticks x 10 ms = 2 seconds
    bot.step(0.5, 0.5)          # left motor command, right motor command
print("after 2 s at (0.5, 0.5): x=%.3f m  y=%.3f m  heading=%.1f deg  speed=%.3f m/s"
      % (bot.x, bot.y, math.degrees(bot.heading), bot.speed))

# 2. Read the sensors with the bot placed anywhere on a track.
track = Track("boardwalk_loop")
x, y, heading = track.start_pose()
bot = Bot(noise=False)
bot.reset(x, y, heading)        # put the bot on the start line
print("sensors on the start line:", [round(v, 2) for v in bot.read(track)])
bot.reset(x, y + 0.01, heading) # slide it 1 cm sideways and look again
print("sensors 1 cm to the side: ", [round(v, 2) for v in bot.read(track)])
