function [rotvec, teta] =  get_rotvec(R)
   teta = acos((trace(R) - 1)/2);
   if teta==0
       rotvec = [0;0;0];
   else       
        rotvec = (1/(2*sin(teta)))*[R(3,2) - R(2,3);...
                                    R(1,3) - R(3,1);...
                                    R(2,1) - R(1,2)];
   end
end
