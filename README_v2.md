 **Simplified Data Structure**
Each saved path contains:
```matlab
path.path_id           % Unique identifier
path.config_id         % Which start/goal configuration
path.trial_id          % Which trial succeeded
path.P0, Pm, Pf        % Start, intermediate, goal positions (2x6)
path.th0, thm, thf     % Orientations (6x1)
path.phase1.positions  % Full trajectory (12 x K1+1)
path.phase1.thetas     % Orientations (6 x K1+1)
path.phase1.switch_seq % Group sequence (K1 x 1)
path.phase1.u_linear   % Linear inputs (K1 x 1)
path.phase1.u_angular  % Angular inputs (K1 x 3)
path.phase2.*          % Same structure for Phase 2
```
