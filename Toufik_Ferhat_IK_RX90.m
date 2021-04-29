function [conf] = IK_RX90(p,R,q_k)
    
%   autor : Toufik Ferhat
    % p : End-effector position
    % R : End-effector orientation
    % q_k : Current configuration

    % There are 8 solutions to the IK of an RX90
    % We will store them in 8x6 array (one solution per line)

    % Get RX90 data (length and DH params) 
    % dh is Denavait-Hartenberg table parameters
    [L2,L3,L6,dh] = RX90data;
    display(L2);
    
    % si la position n'est oas attteignable	
    na = 0
    if  L2 - L3 - L6 < sqrt(p(1)^2 + p(2)^2 + p(3)^2) < L2 + L3 + L6 
        display('Position atteignable')
        na = 1
    end
    
    
    if na == 1
        %initialise THETA
        THETA = zeros(8,6);

        % Compute 04 position in R0
        p4 = p - R*[0 0 L6]';

        %% Solve for theta1

        %theta1
        THETA(1:4,1) = atan2(p4(2),p4(1));

        %another pssoibility of theta1 is theta1 + pi
        THETA(5:8,1) = THETA(1:4,1) + pi; 
        %%

        %% Solve for theta2 and theta3 
        %We iterate the 8 lines of theta wich corresponds to the possible
        
        for i = 1:8
            %we define lamnda for each theta1
            lamda = p4(1)*cos(THETA(i,1)) + p4(2)*sin(THETA(i,1));
            %A; B; C for each theta1 

            A = 2*L2*lamda;
            B = 2*L2*p4(3);
            C = lamda^2 + p4(3)^2 + L2^2 - L3^2;
            %we alternate - epislon and  + epislon such that we have all the
            %possible solution
            Eps = (-1)^i;
            %We append to the matrix theta2 , theta2 related to theta1 and
            %epsilon
            THETA(i, 2 ) = atan2(B*C -(Eps*A*sqrt(A^2 + B^2 - C^2)), A*C + (Eps*B*sqrt(A^2 + B^2 - C^2)));
            THETA(i, 3) = atan2(lamda*cos(THETA(i,2)) + (p4(3)*sin(THETA(i,2)))- L2,lamda*sin(THETA(i,2))-(p4(3)*cos(THETA(i,2)))); 

        end

        %% Solve for theta5, theta4 and theta6
        % use TH.m function to compute Homogeneous Transformation of the ith
        % frame with respect to i-1

        %We get the homogeneous matrix for the end effector directly since we
        %have the orientation and his x,y z cordinates
        T06 = [R,p;[0 0 0 1]];

        %First we resolve theta5, theta4 and theta6 for the 1,2 ,5 and 6 solution  
        i = 1
        while( i < 7)
            %Calculation of T36
            TH01 = TH(THETA(i,1),dh(1,:));
            TH12 = TH(THETA(i,2), dh(2,:));
            TH23 = TH(THETA(i,3), dh(3,:));
            T = inv(TH01*TH12*TH23)*T06;
            %theta5 
            THETA(i,5) = atan2(sqrt(T(1,3)*T(1,3) + T(2,3)*T(2,3)),T(3,3));
            %theta4
            THETA(i,4) = atan2(T(2,4),T(1,4));

            %Calculation of T56 for theta 6
            T05 = TH( THETA(i,1), dh(1, :))*TH(THETA(i,2) , dh(2, :))*TH(THETA(i,3), dh(3, :))*TH( THETA(i,4), dh(4, :))*TH( THETA(i,5), dh(5, :));
            T56 = inv(T05)*T06;
            %theta6 for 1,2 ,5 and 6
            THETA(i,6) = atan2(T56(2,1),T56(1,1)); 

            %We incremente i condionnaly so that we deal with 1,2 , 5 and 6
            if (i == 1) || (i == 5) || (i == 6)
                i = i + 1
            else

                if i == 2 
                    i = i + 3
                end
            end

        end

        %Since For the other Solutions : 3,4, 7 and 8 we know that they are related to 1, 2, 5 and 6 
       %We just use the vales that we found in the prelemnary questions 

        THETA([3 4 7 8],4) =   THETA([1 2 5 6],4) + pi;  
        THETA([3 4 7 8],5) =  - THETA([1 2 5 6],5);
        THETA([3 4 7 8],6) =   THETA([1 2 5 6],6) + pi;

        %First we restrict the values of theta to [0, 2*pi[
        THETA = mod(THETA, 2*pi)

        %All the values of theta are between (-pi , 2 pi)
        for i = [1:8]
            for j = [1:6]
                if abs(THETA(i,j))> pi
                    THETA(i,j) = THETA(i,j)-2*sign(THETA(i,j))*pi;
                end
            end
        end

        %On chois la configuration la plus proche de la confguration courante
        theta_moyen = [0 -pi/2 pi/2 0 0 0]';

        distance_min = inf 
        k = 3
        for i = [1:8]
            %on calclule la différence entre la configuration actuel et la
            %configuratin de la solution du MGI

            distance = norm(q_k - THETA(i,:))
            %on choisis le minimum
            if distance < distance_min
                distance_min = distance
                k = i
            end

        end




        display(THETA);
        conf = THETA(k,:)';

    else
        conf = q_k

    end
        % return the kth solution of the Inverse Kinematics Model

    
    




