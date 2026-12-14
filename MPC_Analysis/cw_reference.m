function r = cw_reference(p, t)
%CW_REFERENCE  Arm-angle reference (rad): 0, then amp from t_on, then 0 from t_off.
r = deg2rad(p.ref.amp_deg) * (t >= p.ref.t_on & t < p.ref.t_off);
end
