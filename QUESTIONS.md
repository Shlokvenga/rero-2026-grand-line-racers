# Part A: Fundamentals (300 points)

12 questions, 25 points each. Put **numbers only** in `answers.yaml` (no units, no text).
A wrong answer scores 0 but costs nothing. Each answer is marked correct if it is within the
tolerance given.

Questions 1 to 6 are the same for everyone.
Questions 7 to 12 are about **your own bot**. Every team's answers are different, so
another team's numbers will be wrong for you. `lab.py` shows how to run these experiments.

## Fundamentals

**Q1.** `data/step_response.csv` is a system's response to a step in setpoint from 0 to 1.
What is the percent overshoot? (answer in %, within 0.5)

**Q2.** For the same data, what is the 2% settling time: the time after which the output
stays within 0.98 to 1.02 for good? (seconds, within 0.15)

**Q3.** A plant `G(s) = 4 / (s + 2)` is put in a unity feedback loop with a proportional
controller `Kp = 3`. What is the steady-state error for a unit step setpoint? (within 0.003)

**Q4.** The bot's 8 sensors are 12 mm apart, so sensor `i` sits at `(i - 3.5) x 12` mm from the
centre of the bar. The readings are `[0.02, 0.05, 0.10, 0.60, 0.90, 0.30, 0.04, 0.03]`.
Using a plain weighted average of position by reading, where is the line? (mm, within 0.05)

**Q5.** A differential drive bot has wheels 0.12 m apart. The left wheel does 0.30 m/s and the
right wheel does 0.50 m/s. What is the radius of the circle its centre drives? (m, within 0.005)

**Q6.** A discrete PID has `Kp = 2`, `Ki = 0.5`, `Kd = 0.1` and `dt = 0.1 s`. The integral is the
running sum of `error x dt` (including the current error) and the derivative is
`(error - previous error) / dt`. The errors so far are `1.0`, `0.6`, `0.3`.
What is the controller output at the third step? (within 0.005)

## Your bot (measure it with noise off: `Bot(noise=False)`)

Each experiment starts with a fresh bot standing still on open ground, heading 0.

**Q7.** Motors ignore commands that are too small. Give both motors the same command `c`.
What is the smallest `c`, to 2 decimal places, at which your bot moves at all? (within 0.011)

**Q8.** Command both motors at 1.0 for 5 seconds. What is `bot.speed` at the end?
(m/s, within 2%)

**Q9.** Command both motors at 0.6 for 4 seconds. What is the bot's heading at the end, in
degrees? Anticlockwise (turning left) is positive, and `bot.heading` is in radians.
(within 3% or 2 degrees, whichever is larger)

**Q10.** One of your motors is weaker. With the left motor at 0.60, what right motor command
makes your bot drive in a perfectly straight line? (within 0.005)

**Q11.** Command both motors from standstill to 1.0. How long does `bot.speed` take to first
reach 63.2% of the speed it finally settles at? (seconds, within 0.015)

**Q12.** One of your 8 sensors is dirty and reads lower than the others when it is over the
line. Which one? (its index, 0 to 7, exact)
