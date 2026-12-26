import sys
sys.path.insert(0, '/home/rosuser/tb3_nav2_trial')
import mission

goals = mission.GOALS[:5]
assert goals == (('1', 1.65, -1.50), ('2', 1.90, 0.00),
                 ('3', 1.65, 1.50), ('4', -1.65, 1.50), ('5', -1.90, 0.00))
mission.GOALS = goals
raise SystemExit(mission.main())
