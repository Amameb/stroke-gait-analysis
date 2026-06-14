function qout = quatconj(q)

qout = q;

qout(:,2) = -qout(:,2);
qout(:,3) = -qout(:,3);
qout(:,4) = -qout(:,4);

end