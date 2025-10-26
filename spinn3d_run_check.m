rpt = spinn3d_energy_check(robot, log, sim.q_ref, gate, caps);
disp(rpt.summary)
% => "Energy descent monotone ratio: 97.8%;  P<=Pbud violations: 0.0%"