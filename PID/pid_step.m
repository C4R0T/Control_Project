function [u, st] = pid_step(e, st, gains, ts)

if st.first            
    st.e_prev = e;
    st.first  = false;
end

a    = gains.Tf/(gains.Tf + ts);
st.D = a*st.D + (1 - a)*(e - st.e_prev)/ts;

I_new = st.I + ts*e;
u_raw = gains.Kp*e + gains.Ki*I_new + gains.Kd*st.D;
u     = min(max(u_raw, -gains.umax), gains.umax);

if u == u_raw          
    st.I = I_new;
end
st.e_prev = e;
end
