
clear;
clc;
close all;

%%\ 1. State-space model

A = [0 1 0 0 0;
     76.2755 0 0 0 0;
    -86.1175 0 0 0 0;
     0 0 0 0 1;
     0 0 0 0 0];

B = [0 0;
    -0.5021 -0.5021;
     0.5024 0.5024;
     0 0;
     0.8961 -0.8961];

%%\ 2. Controllability analysis

controllabilityMatrix = ctrb(A, B);
controllabilityRank = rank(controllabilityMatrix);
numberOfStates = size(A, 1);

fprintf('Controllability rank: %d/%d\n', ... %[output:group:94628e7d] %[output:8d552b13]
    controllabilityRank, numberOfStates); %[output:group:94628e7d] %[output:8d552b13]

isControllable = controllabilityRank == numberOfStates;

if isControllable %[output:group:11faf01a]
    disp('The system is controllable.'); %[output:2a6c9cc0]
else
    disp('The system is NOT fully controllable.');
end %[output:group:11faf01a]

%%\ 3. LQR weighting matrices

Q = diag([10, 1, 1, 10, 1]);
R = diag([1, 1]);

%%\ 4. Calculate optimal feedback gain

K = lqr(A, B, Q, R);

disp('LQR gain matrix K:'); %[output:4df90219]
disp(K); %[output:3c262518]

%%\ 5. Closed-loop stability

Acl = A - B*K;

closedLoopEigenvalues = eig(Acl);

disp('Closed-loop eigenvalues:'); %[output:4e68ed42]
disp(closedLoopEigenvalues); %[output:7d339ca6]

isStable = all(real(closedLoopEigenvalues) < 0);

if isStable %[output:group:5cafdaf9]
    disp('The closed-loop system is asymptotically stable.'); %[output:0e80aaad]
else
    disp('The closed-loop system is NOT asymptotically stable.');
end %[output:group:5cafdaf9]

%%\ 6. Initial-condition simulation

initialPitch_deg = -10;

x0 = zeros(numberOfStates, 1);
x0(1) = deg2rad(initialPitch_deg);

sys_cl = ss(Acl, zeros(size(B)), ...
    eye(numberOfStates), zeros(numberOfStates, size(B, 2)));

t = 0:0.001:5;

[y, t_out] = initial(sys_cl, x0, t);

%%\ 7. Plot pitch response

pitch_deg = rad2deg(y(:,1));

figure; %[output:31ae29b8]

plot(t_out, pitch_deg, 'LineWidth', 1.5); %[output:31ae29b8]
hold on; %[output:31ae29b8]
yline(0, '--'); %[output:31ae29b8]

grid on; %[output:31ae29b8]

xlabel('Time (s)'); %[output:31ae29b8]
ylabel('Pitch angle (degrees)'); %[output:31ae29b8]
title('LQR Pitch Response'); %[output:31ae29b8]

legend('Actual pitch', 'Upright position', ... %[output:group:93489f07] %[output:31ae29b8]
    'Location', 'best'); %[output:group:93489f07] %[output:31ae29b8]

%%\ 8. Calculate settling time

settlingThreshold = 0.02 * abs(initialPitch_deg);

outsideBand = abs(pitch_deg) > settlingThreshold;

lastOutsideIndex = find(outsideBand, 1, 'last');

if isempty(lastOutsideIndex)
    settlingTime = 0;
elseif lastOutsideIndex < length(t_out)
    settlingTime = t_out(lastOutsideIndex + 1);
else
    settlingTime = NaN;
end

fprintf('\nPitch response performance:\n'); %[output:9ed8832b]
fprintf('Initial pitch: %.2f degrees\n', initialPitch_deg); %[output:23a76026]
fprintf('Settling band: +/- %.3f degrees\n', ... %[output:group:302c4dd5] %[output:69465b8b]
    settlingThreshold); %[output:group:302c4dd5] %[output:69465b8b]

if isnan(settlingTime) %[output:group:6d8a54f3]
    disp('Settling time: Not reached within simulation time.');
else
    fprintf('Settling time: %.4f seconds\n', settlingTime); %[output:704bc0cb]
end %[output:group:6d8a54f3]

%[output:30433e05]

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
%[output:8d552b13]
%   data: {"dataType":"text","outputData":{"text":"Controllability rank: 5\/5\n","truncated":false}}
%---
%[output:2a6c9cc0]
%   data: {"dataType":"text","outputData":{"text":"The system is controllable.\n","truncated":false}}
%---
%[output:4df90219]
%   data: {"dataType":"text","outputData":{"text":"LQR gain matrix K:\n","truncated":false}}
%---
%[output:3c262518]
%   data: {"dataType":"text","outputData":{"text":" -153.4625  -16.8037    0.7071    2.2361    1.7307\n -153.4625  -16.8037    0.7071   -2.2361   -1.7307\n\n","truncated":false}}
%---
%[output:4e68ed42]
%   data: {"dataType":"text","outputData":{"text":"Closed-loop eigenvalues:\n","truncated":false}}
%---
%[output:7d339ca6]
%   data: {"dataType":"text","outputData":{"text":"  -9.2666 + 0.0000i\n  -8.2269 + 0.0000i\n  -0.0912 + 0.0000i\n  -1.5509 + 1.2658i\n  -1.5509 - 1.2658i\n\n","truncated":false}}
%---
%[output:0e80aaad]
%   data: {"dataType":"text","outputData":{"text":"The closed-loop system is asymptotically stable.\n","truncated":false}}
%---
%[output:31ae29b8]
%   data: {"dataType":"image","outputData":{"dataUri":"data:image\/png;base64,iVBORw0KGgoAAAANSUhEUgAAAeUAAAEjCAYAAAAMgRnLAAAQAElEQVR4AeydC6xV13nnv9gT4obHlSniFRruBYoFojPiaZJRAaljYglKVIOwhskMZhocAiUFlMLEQh3SQSFQq5AwlxJDheh0GECAFAptWiYS4LTGgCGTUmhuCFwSykvEDC+PjZtk7m\/F62bdwz7Pe\/Y5e+\/zR3x3773e32\/ts769HnvtJ\/r27ftziRjoHtA9oHtA94DugfrfA0+Y\/omACIiACIiACCSCQDaNciLQqhAiIAIiIAIiUB4BGeXyeCm0CIiACIiACMRGQEY5NrRVT1gJioAIiIAIZJyAjHLGKzit6u3cudPeeOMN41iqDuvXr3dxiOdl\/\/791tLS0iUJrnH3YaKOpeQblV+YFv4+42effdaOHDniyrd06VLv7I5cUx7K5RxK\/EP65FdJXPIiHvHzSSkMSiyqgomACJRIQEa5RFAKFhOBKiQ7d+5cO3bsmE2ZMuWx1AYPHmy7du0yDN9jngUcRo4cWdYDQVRSlAfDGeXn3fCfN2+ev0zUsRoMEqWQCiMCKSAgo5yCSlIR8xOgx\/fiiy9ajx497NGjR7Zx40b7xCc+4WTZsmX24MEDF3nWrFlGb9VdBH\/a2tpcWB+H4\/Hjx12I5uZmw+C7iwJ\/rl27ZhhW4nohXaKMGzfO5fvmm2\/ac8895\/LavHkzXokRyurL7Y\/lMkiMMiqICKScgIxyyiuw0Ys\/c+ZMozeMQW5tbbW9e\/d2IsEQrl692hnmXr162QsvvNDpV+jkrbfecga+UJgifnb69GkXhIeFoUOHOsOcO3zN8DC9aQKiAz16es5cI5yHQ8vEj3qwICy9Wvx9eNLGvVLJx4CHoHDYmxGKqAcX8vdl4Zgbjji4IYxilFL2Yjxg49MhzbAM5EOeIQ+ucad8XogThuG8VJ0JKxGB7hKQUe4uQcWvK4EJEya4\/G\/fvm2nTp1y5+EfDPOZM2ec04gRIx6bX3YeOX\/Gjx\/f2fO+cuVKjm\/xSxrxadOmuYA8LFSSBsbBG2yXUMcfHizWrl3rDHzHZef\/Pn362CuvvGL4e0eMNEbMX5d7jGKA0XvttdfcQ5BPj4eO5cuXd5keoOzk78NwJNzChQsfKzvujDLklh3DD0ficuQ6iseGDRsiRzNIMywD+YT5Y5CXLFni6pk8vBAn5Faqzj6+jiLQXQIyyt0lqPiJIMAw9eXLlyPLcvXqVeeO8erfv787939ohH0vyR99448xx6j7sPmOvpfr49PjxY3whdKYP3+++WFiPwS+atUqZ2SaO4bOiY8\/Q8p+KB7jldvjx+3EiRNuaBxjRFrELfUhpFQGixcvdoY\/HO5GV\/LiIQTjiVAe3EopO+EoL+VGT+LgBj9GQTjnyDXn5Ec4whMPY8v0Bfni74X7AWaEJQ7ulGvSpEmc2oABA5xBDsP5vP2UAwEXl6Az4SQiUC0CMsrVIql0MkOAxp5GHwNZqVL0kJnfriSN0GAcOHDAFYGHAz8nnZsmhsWH48Hk4sWLLk53\/uQywOhh1EgzNOJwwq1fv342ceJEI3\/KgxsPNzyo8BCRr+xw2rNnj4tHnK1btxp5cz5kyBAO5kdDeBjw8\/Hkc\/ToUefv83YXH\/wJH4ZOnjzppjA+8HKHmzdvuikKdNq0aZNbGQ9DjDhlhXepOrsE9UcEqkRARrlKIJVMfQnQuNKIRpXCN+5RfjT0NMT0qrwxiWrko+J6N4wIxol0vEydOrXL\/LYPW8rRl\/fevXt269atolFKDZcvoVIYMMLASEO+NEL3NWvWdBpW3L1xxkAz14tbqUKdUreEv3HjBodO8Ya10yE48aMjgVOXU9Ye7Nu3Dzcn5IFxpowMlZNvOTq7RPRHBKpAQEa5ChCVRP0I+AVVoSFlvpAFPMwNMifIcCQlLGS86Blt27bN9Z4YEg3nH4lbS\/EGBSOIYahV3oUY8HAAP8rCMK9\/+PDH8CGEXuzs2bPdcDr+hCce4oe5OUdgzcgA51FCWv5haeDAgV2CEI\/4XRzLuKDXTfmQ8KGMoXKGzMvRuYxsFVQEChKQUS6IR55JJ3Do0CHXK6NxZuEOBpleEHOs9NDo\/dALQg+GO2nkOY8S4vneE3GYT4wKF7eb7wFSBoZ+yY+eGz04enIspMItDsnHAG7eOPKQw8MO+fPgQ5koG2XE3a+Axo8wDLd7wxz1oBEa6kWLFnUuJPMPJ76HzLC572mTF\/FIP98iP\/zyCWWj3JSVMvNA4lfqE4fRilJ1JnziRAVKLQEZ5dRWXWMUnIaYxjNXvBGg4WROkrlJDDMrgQmLQQ4JMcSMAQ\/dos7pPTGcix+LrTDynMct9M5YkITBxTC2t7e7LNEDffAjDHoePnzY+cX1Jx8D8iV\/HhZ42KFclI9y+AcejBvzubjhRxiEc9zwIwznXtAL\/cJw1AHlIEw4z8w0AeEITzzKQ\/1zHxC2VGH+mIeMUBd04hp3\/EmrFJ0JJxGBahGQUa4WSaVTNwIYMYZPfW8sqiA04AxJRvnlum3ZssUtDMLIR63szQ3fnevQ4ITpsDIbwxO6YSxWrlxZ8Vx1mFax8ygGcCZ\/yhHGp5zegOJOzxg3zkOhfvAL3TCq27dvd6Md3h2DjP7+GoPLcDjxvRtHHrReeumlinjwYPDyyy93yZc00Y0eM\/5cl6ozYSWxE2iIDGSUG6Ka06ckjTJzffmERprGOtSMBj9feBp6v6sX8YhPWPIJ0+CcBpkVuPgTjvC454rPr1AYHydMMzRgpE188kLC8hAONy+UiXR8mvnyz+fu43EM8w3zxA8hH\/Ijb8pH+Fx3\/BDKiV8ouOEXCuUKw\/jz+\/fvG3n4sFHlISzxfRiOxPHlwj8sM\/njhuRzJy5pkJYXdCY88bxwjbsPwzFM34fTUQSqQUBGuRoUlUbiCdDQ07DSwCa+sCqgCIhA4xDI0VRGOQeILkVABERABESgXgRklOtFXvmKQAMTYK6WdQAI5w2MQqqLQBcCGTHKXXTShQiIgAiIgAikkoCMciqrTYUWAREQARHIIgEZ5QTXqoomAiIgAiLQWAQa2igPGjTI2J1IMk4cxomBfge6B7JyD9C2W0r\/NaxRptLYJKC1tdUktWSgvHS\/6R7QPRDvPUDbThufRrucGaPM\/rXsY8sWfAjbFRaqECqMp0LCrF271tg3OS2y9JW15mXZ+j8zLyu2\/rV5+eNvftf+1\/efsD\/Y\/d0usuqvb1m58srfP2lxSzll2vTdJ8rWodT0c3nV8po6+\/aPP2R\/3FF3vh5rffT3UrWP6\/\/8r+wffvIh41gobX9f1\/NYTjvAbmRpbENK0TGtulFu2nbaeOombZIJo4xBxrCyry677fDFF7ZVZNP5Uirk+vXrRtx6ynd\/eN2Qf\/yXwYb8U8\/x1jb4t+2Ho152cvkTawz50fPfsPaOcy8\/HP058\/KDj\/22eTn+xATb1faE\/VPPCR3pfcwdOT\/\/L4OtXKExjVvKKdO3f\/xE2TqUmj6MKpFqxKHONn33SePo67HWR38vVfv4nadnuQc7joXS9vd1PY\/8xkqVbw5YZL\/9l\/\/K3vw3a6zUOOWE4zdfLznw1Kftd7\/9pP198+dc20M5fHuUlGNbRxuZK3tuDrFNHQ\/upbT9SQyTCaPsv6TjN5Fn16aDBw+6eVIMdiHwp06dsrfffrtQkKr6PdE0yD7yr2c66TXzv1rTf9hq\/V45ZX2XHHTSu8MN+ehvvmxPdYT78NDxhjzZEQ+ppDBhvJ\/evW7lyvtX3rK4pdQyffjdtw0pNXy54SrhqzjFCVBnxUJRV8XCNJo\/v916yq13PmRh\/rRFSRLayCjhwd1S+i8TRpnvrLI5PcbY18PJkyfd6aRJk9wx3x++x3vnzp183t1yxwB\/+OPjnQEOjS9GF+Fm4gbPlwmNFIJBfPd7hwx55\/XXDLl\/6MuG3P2LRebl7dZZ5uWnf\/Ef7Zljy+z91n9nt78ysVPudIQpV+7+z448YpZSy\/TOn821YW\/+kf2sQ79S45QTLmRV63PqCt2oO1+PtT76e+kXx456D+6v7ri9f+Sr9mv\/57\/bu\/t+v\/N+zU3vwV\/+4p7mvq6n8PsqVX568s\/tV9u\/ZRxLjVNOOH7z9RJrO2JNN066docy0A4lTWgfc6X\/R39uSL52NenuqTfKLS0txufWbty4Ecl6yJAhke5xOWKI6QnTC6b32\/SZrYYBjjK+3Ezc5NzwvhGioaIhxiB4Y4JRfNBhhJF3Xt\/WYZS32XsdRhp5\/0cdvdgP5GcdveBQ4tJR6cZHgB5lWIe1Pg\/vp+qen7GP\/t+L9uTNf7RC6XJP11v8b6yU489O\/bn1u\/It41hK+HLD8Juvl7x\/ZL0N\/P4ue\/L1TUYZaIeSJr6NDI9PHVhkf\/ZbP43vRxpzyqk3yt3lM3z4cBs7dqyNGTPGnnnmmZKkqanJQvnogJbO3vDY\/\/JNG\/Pv\/9Ce+bczbGjvn3dKS89H1vzeD+xjP9htA09vtF\/d\/xnr\/7\/\/wJ3j9tSV1w356N2L1tve6ZJ+qeUKw7V0PKz07NnT+vTp0yUtX+4wbDnnPn7UsZx0wrBRaXm3MBzn6MWDFueFxMePOhaKV8gvKi3vViheIT8fn2Pv3r0trLNC8Qr5kVaUFIpTyC8qrdCtUFzvl1tvYfzccx+n3GNuOrnXPr1yjrlphNekk6sXbsUkTCPqvFj8KP+odLxbVPhS3HLvR5+eP5aSRm4YHzfqmBu21GufVnNzs5uyTOsCL2\/LGt4oT58+3datW2df+cpXbOXKlSUJBhx5ZsIUGzjji\/bR393b2Rv+T6N+Zsj8Z96z\/zzsbVv4az+2xf3\/wRYN\/Cf7\/Oj\/Z194frQtf\/G3HsuH9PJJqeUKw7HYbdiwYTZq1Cj3wJGbdhi2nPPcdMLrctIJw4Zp5J6H4ThHLz63t3jx4scY4u8lN53w2ocp9ximkXteblo+fJjO6NGjLawzH6bcY5hmeF5uOj58mEbUuQ9X6Jhbb1HpeLdC6RTy8\/HzHQvFzeeXLy3ciZOrF27FhLiFpFj8KP9qp0ceufdjbh6EKVdy0wivy03Lh\/dpLFiwwL3eyutQ3sCl8djwRnn37t22YsUKe+WVV2zDhg0lyfkf\/8Tam2fbpWf\/0H7S\/HxnvTMcvW3vX9nm1Yut9Uufta\/\/4e\/bxv9WWrrnzp2zfFJqucJwW7ZssUuXLtn58+cj0w3DlnOer4y4l5NOGJa4+SQMxzl67d+\/3zZt2lSwrvKlhzvpVCLEzSeVpEecML0LFy50qTP8K5EwzfC8krSIE6YRdU6YYpJbb1HpeLdiaeXz9\/HzHfPFK+SeLy3ciZerF27FhLiFpFj8KP9z56rbfpBH7v2YW2bClCu5aYTX5ablw\/s0duzY4V5t5ZWozkY5hSepN8qXL1+2Bw8eGIu9ovhfvXo1yrnTjUVe3nB9\/\/vft0Lygxv37Mf9p9iTn\/kf9t7Q3+xMw88JM69xbtcf2cVzZwqmE5XH3bt3LZ9EhS\/F7eHDh3b\/\/v3IdEuJHxUmXxlxjwpfNhJwlQAAEABJREFUihtx80lUfOqUeo\/y82750sPdhyn3SNx8Um5aPnyY3r179yysMx+m3GOYZnhebjo+fJhG1LkPV+wY1ltUOt6tWDr5\/H38fMd88Qq550sLdx8v1Mu7FToSt5AUipvPr9rpkU\/u\/ZibB2HKldw0wuty0\/LhfRrt7e3u1dazZ892ts1pPEm9UQY6i7x4Lzl8\/cmvuvarsAlXqbB466O\/udC9ssSrSqRDrxhjzKIsFkGwOAV3iQiIgAiIQHUINGIqmTDK\/v1k5hmpRIzzrFmz3FNT+JoUfuUKBrnpM98wb4yJjzG++xefcysSWR2Lm0QEREAEREAEuksgE0YZw8vkPr3lN954w803Xrt2zVatWtUtPr53\/GTTIJcOvWNeWaJnLGPskOiPCIiACIhAWQQKB86EUUZFDPNzzz1nbLOJzJ8\/H+eKhN4xBtn3jjHG77z+mjFnzDuWFSWqSCIgAiIgAiJQhEBmjHIRPUv2xiCHw9UYZHYaeuf1bSWnoYAiIAIiIAIiUAmBtBrlSnQtGscb5K7D1Z9zOxAVjawAIiACIiACItBNAjLKHwDMNcjvfDBcrbnjDwDpIAIiIAIiEDsBGeUOxFEG+Z16DFd3lEX\/RUAEREAEGpdAwxvl95\/qa0\/N+Zr7PBm3wTsdPeR3ZJBBIREBERABEagxgYY2yrfeMbvxzDzDMMP9HRlkMFRblJ4IiIAIiECJBBraKH\/7x0\/YP\/zkQw4VG4K8ox6yY6E\/IiACIiAC9SHQsEb5H\/9lsO1q+4X67rWnQ1+uTw0o13QSUKlFQAREIAYCv7BKMSSc9CSf+o2Zrogffvdte2\/f77tz\/REBERABERCBehJoWKM8\/MJr9pVP\/tQGfn+XYZjrWQnKWwQSQkDFEAERqDOBhjXKcP+NX\/25IZxLREAEREAERKDeBBraKNcbvvIXARGoAQFlIQIpIiCjnKLKUlFFQAREQASyTUBGOdv1K+1EQASySUBaZZRATYzy0qVL7Y033sgr+FeLb0tLi+3fv9+qmWa1yqZ0REAEREAERKAQgdiM8rPPPmtHjhxxhnjChAmd3znmW8ehzJs3z6ZNm+bCEZ54hQpczG\/NmjU2ePDgYsHkLwIiIAIikDQCKo\/FYpQxrCtXrrTVq1c7Yzx\/\/vy8qC9fvmyzZ8924QhPPOLnjZDHgzgY9ZEjR+YJIWcREAEREAERSDaBWIzym2++6Qwtx3LUJzwGmmM58TDIa9eutXv37tn27dvt0aNH5URXWBEQAREQARGIi0BZ6cZilMsqQRUCY8Sfe+459yBw\/\/79KqSoJERABERABESg9gQyYZS7g2348OE2duxYa25utqampsxI7969rWfPntanT5\/M6ET9ZFUv6daUyvtU92Ny6o02fNy4cTZo0KDumIS6x62JUW75YEX0zp07ncLr1693C7tYkc1KafydR4E\/cXlNnz7d1q1bZwsWLLAxY8ZkRkaPHm3Dhg2zUaNGZUYn6ierekm3dP72dD8mp95ow1tbW91aprjsRS3SrYlRZkU0PbYtW7bY3LlzbfLkydbW1masvEZJ\/DnWQ3bv3m0rVqywHTt22Llz5zIjFy5csEuXLtn58+czoxP1k1W9pFs6f3u6H5NTb7ThS5YsceuK6mFLqpVn7EaZXnCvXr3szJkzxtzvgAEDrEePHnb69Glj5fXFixfdK0ws1iqmVNjDrlYv+86dO85wtbe32927d2ss8eXHoreHDx8ac+zSKz7O1WSb1TqDUVZ1y6peaawz2nDszNmzZ4uZkkT7x26U+\/fv7+Y1PYUhQ4a41dE3b970TiUfV61a5V6d8u85s1Ibw15yAgooAiIgAiIgAgkmELtRztV94MCBzihfuXKl04unzVu3bnVe6yTdBFR6ERABERCBygjEbpQZsr527ZqNGDHCPvWpT7mhaq5xZ8ia1XIMYavHW1kFKpYIiIAIiEB2CMRulEHlF3L5Iwu+mGtm9y4MNMPShKuG7N2716ZOnWqbN2+uRnJKQwQ+IKCDCIiACMRPoCZGmV4w87\/MBbPJB71k71ZoC8741VcOIiACIiACIpAcAjUxyslRVyURAREICehcBEQgWQRklJNVHyqNCIiACIhAAxOomVFmURdfcfLvF3PNbl68e9zA\/KW6CIhA1QkoQRFIL4GaGOWlS5fahg0bbNu2bXb8+HFHi1eg9uzZ43b3kmF2SPRHBERABESgwQnEbpRZZT1t2jQ7ceKEsTI65M017rwuRbjQT+ciIAIiIAK\/JKCzxiAQu1HO3dErCiv7YhMuyk9uIiAC9SHA13bYR6Aawocb\/BfZqpFeUtLIql7wTZJu3Iv1+RXUPtfYjTLD1OzYxU5eUerhjj\/hovzlJgIiUHsCNIKrV682vrpTDfmTP\/kT+\/znP+++yFaN9JKSRlb1gm9tdGst6R7jXuSerP0vofY5xm6UeR\/56NGjNnLkSGNuOVSRuWTc8Sdc6KdzERCB+hGgAaS3tHbtWuPLO5Il4rCkPgy2b99u3Ivck\/X7RdQu59iNMqqwu9ayZcts1qxZNmXKFLfV5q5du9wir40bN2r3LSBJRCCBBK5fv+6+8MbXdyRnxOJM7Rmk8atP3fkp18QoU0B28WI3L3b18sJ2mCz2wl8iAiIgAiIgAo1OoGZGudFBS38REAEREAERKEagZkaZzULK2jykWMnlLwIiIAIxEGDtC5scsealnORp4w4fPmxz584tJ1resOTPBkuVvC4axi2nXJSddppj3oLJI1YCNTHK3ORxbx7CTcgPycvOnTtjBafERUAEskcAA8i+Cm1tbW5xEQYtjVry5T0+AqQFtOmrvdiNsr\/J2SQkd\/6Ya9y7u3kIBnny5MnGojHmq1lUNnjwYEugYU7fHaISi0ADEZg4caI99dRTRo8XtSdNmsShi9De+If\/Y8eOuZ4xxpuV6n379rXly5e7N00IF\/Z0CUMvlE6KT5A2yqfFkWvvV+hI2oRFiIeE6eJP3p\/+9Kctt1ykiz9xEK8D7l5+53d+x\/BDSId23PvpGC+B2I0ym4KwOUghNfAnXKEw+fy4WTDqGHeMPOFYVHbw4EFrbm52PxjcJCIgAiJQjMD48ePt9u3bbvfBa9eu2YQJE7pEwfDxeg4P\/nQA9u3bZwsXLnRheJf27bffdp0D3jhxjgX+YFB79epl8+bNM9LijRReESWPAtE6vQh748YNF5cOyZw5c9zDQGeAjpPvfe97llsu0o\/SgYeGjijWo0cPe\/TokUsXPWmfFy1ahJekBgRiN8psCsLmIGwSEqUP7vgTLsq\/mBvDMwzTMFwThr1586a7sUI3ncdEQMk2DIGnlxy0LMgTTYMeqzOMEsbq9OnTzo\/eMiNufn6VDgBD27waxoM\/gTC+vFXir3ErVebPn2+0XbRhxDl58qQ9ePCA05KEh4atW7e6sHRI2tvbH3uIcJ7Bn1J0wCCjO9HQi3xop7mWxE8gdqPMDcfmIDzV8YQWqsQQCu74Ey706+45T7ykceXKFQ4SERCBKhB4ssOYZUGiUPihaowj\/qdOnTI6DL4tYTSPXuPVq1fxrprQDjJMvGnTJqPnXGrCGPCw3aTXTHwMb7404tIhX35yL59A7EaZIvE0yTBIrTYP8U+8POHxpEcZJCJQJgEFjyDw7vcOWRYkVzUMGb1gjBrGESPJcDI9ZXrPtCm5cbp77Y0x6dM+Ihja7qar+OkmUBOjDCKMI8M8zJ14iWPzEH5cK1euJEvbsmWLOxb64zfJZ\/65qanJsiK9e\/e2nj17Gk\/2WdEJPbKqV9J0+8hHPhL5s3lw6MuWBfnZ3etd9GOBF78V5mZ9+8SRa+ZY6UUzxUbPeciQIV3iVnJBO8VaGAw\/7SLtY7np8ABBOj4eQ8wY9bD37P38sZo6+DRrdaR++J3kE9pwHnDSvh1n7EaZm4bVe7lD13FUJHm9+uqrzhCxuKGUG3369Oluk\/wFCxbYmDFjMiN84WXYsGE2atSozOhE\/WRVr5rpVuI9\/uu\/\/utx\/EQTmyZD1BhchqzDQoZztRg7ptpo+H3PmflmVlRzDONxzjB3v379DIPP9QsvvPDY8LQ38LRddCYwtIQtRejFz5w50wUlf679XLBzjPhTrg4RSdTN6eMf\/3jBtow2nA9p0PbXrZBVyDh2o+znMPzN150y++EehpYQjD03M2lyLNcgE2\/37t22YsUK27Fjh507dy4zcuHCBbt06ZKdP38+MzpRP1nVK2m6\/ehHP+Ln0TCCob148aJhtHKVZuEXvTAMH1NxLPTyQ9y8\/sSbHhhvOgGs3MaNtoqw7e3t7hUp2qtf+ZVfMabUSJ989uzZ4\/b\/x48eMw8E+Oeu+CZ8lLDS+\/nnn3evLpGnL0du2Khy5dMhN26Srn\/wgx8UbMtow\/lwCh+wSFK5yy1L7EbZD5eUW7Co8KywZkjJi1+5WKlBJo87d+44w8WP5+7du5YV4an\/4cOHdv\/+\/czoRN1kVa+k6QZnfh8pkW4XkyFk2peohDCu4VQb4XwbxBF\/H48V1bgRBjd\/jdsXvvAFt9rah8eQky5+yFe\/+lXnTxzikoZv47jOlXfffdd+7\/d+z726RHyfLuFy45ImYXD3\/lx78XEpEyw4Eg4hLsJ5PeW9994r2JbRhvOwkfYPWMRulP0TIU+iPGnGUalr1qwpa8g6jjIoTREQAREQARHoLoHYjTJzL7xcz1wJQywM1eQKczKEq0QZDD1DS6S\/adMmN5QTpl+LuexKyq04IiACIlCQgDwbkkDsRpn5DIZD\/DBJ1BF\/wlVSAwyzhENAuen7YZlK0lYcERABEUgiAYahCw1tJ7HMKlNpBGI3yqUVQ6FEQAREQAQagIBULEJARrkIIHmLgAiIgAiIQK0IxG6UmStmzjic5813rvnfWlW78hEBERABEagagSomFLtRZq6Y9+co8\/HjxzuX7zP3yzXuvKPHzjl85YT3+3CTiIAIiECtCPBaJfseRHUMcKNjQQejkvIQj\/ikUyx+sbCFylks7e76s6gWPTjmlqNYububdyPFj90oU3nsKdvW1mYsTgjhco07\/rw4z+cX2XqOOGE4nYuACIhAWgnQMWExa9oXnbKoFj045tZFVnTM1ase17EbZb+jF18wiVIQd\/Y07d+\/v\/MOz52D\/oiACIhAggjs3LnTvv71rxs9a6bijh07ZvQefRG9P+7IF7\/4RaOH6XvKdDp8XOKTFv5hGuzqhR+CHz1R4rFrIdtpzps3z6JGFQnHVptf\/vKXjbyJT17E9eUjDGnih+SmQ\/lxRwhHeOJSPq4XLVpkueUgDH5eR8KTLmkg+BEGd46UEb3xQ0J\/wjSyxG6U\/Y5ebJYeBRp3dg8iXJS\/3ERABJJD4OmnnzY+4lKuWIF\/5ablwxdIsmgZ0aNQ\/GJ+7GfNPthMw+3bt8\/Y3hGj5eOx5zx7WfO65uuvv+6d3ZHNjjjBsCIf+9jHjI9e4OaFfRfwQ2gfFy9e7LYAxcCzFSdTfnUe76AAABAASURBVIw0+vDhkbQ++clPGvlTPj5SgRHFMGMQ165da+x8hR9fpmJjJwwoaXD0eeNPONIhLv4I23sWKwfpkC7p+3TIl\/xJgzKiN\/ohXkf8Gl1iN8rs6MXNy3eTqagQONe44487Q9fccAyFcJ0FkQ4ikCUC9ODoKZUrhRiUm5YP35000aNQ\/GJ+TLv54ehDhw4Ze17zUQsfL187hlHiIxXse03biPj2z8fliBt+CHtyYyhDw0iYQsI6Ht+O0itlBJIHCT6KgQHcunWri04YwmJAKZtzDP5g+Mt9H5p0SI90SZ\/kyI98yZ9rpLs6kkYWJXajDDRuXp6YqCiGKrxwjTs3NU9yhPVPkZxLREAEkkWAjzPQwJYrhbQoNy0fvjtpokeh+MX8mHbzYTCc9EYZ9fNu+Y5Dhw51XleuXHFH\/ty8edMePXrEaVWEtEjTJ+bzGjBggFFGykqZvT9hicP1gQMH3JbF9MQZ\/g57\/\/iXIl5H0vXhyY98\/bWO+QnUxCiTPU9MLBJgKMML17hTYTyNIZwTXpJkAipboxLgAy4\/\/OEPrVwpxKvctHz47qSJHoXiN6of7THtMkPK9P7ZGlnzvbW9G2pmlGurlnITAREQgdIJ0BmgJxf1iVncGHoN173Q4\/SpM6zM8HLYe\/Z+uUffa\/W9SfzpwTLHynk1hLRI06fl86LnShkpK2X2\/oQljr\/mCA86SYxkcj1p0iQOJYnXkXR9BPIjX3+tY34CNTPKzDPwxMXQNasBuebIvHL+4slHBGpHQDk1NgGGtCdPntxlJTXtFNNszOtiqDwhPoLjh3ZnzpzphnwZ+vX++Y70ROmBvvjii4ahQnglNF\/4St1Jk7SJP2PGDGOOm1eZKCPzy8zL44d+s2bNcgu\/KBvtMe2yj+uN8cmTJwlekpAOC8RIl\/SJRH7kS\/5cS\/ITqIlRZpn8hg0bbNu2beY3DOGpk8UO\/Ai4EfIXUT4iIAIiED8B1r60tra6ldR0HhC+PMeCJRY8hSXAsPL1O8Kw6RFtG8YoDJPv3K+bYd4W+ed\/\/mejl+57mPni4c6DAQ8IDC\/z6hJuUUJ6pE356KH6PCnj6tWrjQcN\/NAPA+r1Y76e9HzcfLoVKwfpkS7pkw\/5kS\/5k74kP4HYjTJPXDy1sTEIT2phUbjGnVXXhAv9dC4CIlANAkqjHAK0SbzG5Ne9cMRY56aB0WPuFX\/CE8+HmT9\/viH+GkNEWJ8OBo2hYeIi3\/nOd3xQyw2LBwaO8MTz18QL88A9FHr9hEHCuITxeeCHkD7uCHkQHnck1A0d0YMjYYlHGMrh0\/Q6hv6EIR5hcOfIdW5Y8iV\/wjSyxG6U\/eYhhSAzrEG4QmGK+dEb54nMi3rfxYjJXwREoNYEGM5lGo\/2yufN8DI9b4yVd9OxcQnEbpQZpmaRRLgwIsSNO\/6EC93LOWduh2EWhlx4KmMfbQ2Ll0NQYUUgXQTSWloML8PhDD\/7DgS60NvkKBGB2I0ywxFHjx41NgkJnw5BT28Wd\/wJh1sl4p80ed+Z+AyvaFgcEhIR6B6BsWPHuvlH5gQl4xyLr33ta4ZUyuPv\/u7v3Lw1u4Ah3Ukrtwzvv\/+++8YAeeT6pfV60KBB3buJUxY7dqMMD+YOWFrParwpU6YYe7fSq6U3S68Wf8JVKjxl5s5H0AOvND3FE4FGJ3D9+nW3Ivezn\/2ssfhJ0loDDsoj6j5jgRiLxrgnG+F3WROjDEiGbZjcZ3jZS7iIgDDVEoazeWWhuz3wapVH6YhA2gjQALJXMT25asiXvvQl+9M\/\/VNbsWJFl15iNdKuZxpZ1QumSdKNe5F7Mm2\/o0rKWzOjXEnhyo3jF1GwCw0LJ\/xwdrnpKLwIiIAZjSA9lGrI2bNn3S5g58+fdz3waqSZhDSyqhdsq6UbaXVXuBcb5TeZKaMc9sZ5l++1114zDHWhyuSLM8yb0bNuamqyrEjv3r2tZ8+eblODrOiEHlnVS7o1pfK3p\/sxOfVGG868edrnoGMxyhhClv371YXFjoQlTiHjWa6f3zkm\/CpJVBrTp0+3devW2YIFC2zMmDGZkdGjR9uwYcOMT8hJr3TUa1brjPsvq7plVa801hltOHPSzEFHtfXVdYsvtViMcthjZf6YxVx8hYTdvLj2wjXupe6Gw2rt0MCH28FVimj37t1unmvHjh127ty5zMiFCxfs0qVLxnCh9EpHvWa1zrj\/sqpbVvVKY53RhjMXvn379krNQSLixWKUQ81aWlqMfV7b29vdUv3Qjx1hcMefcKFf1DnhvUHnyIprwmGcc7ecYxN2Nlm\/evUqQfIKX4vBcFGOu3fvWlaEd78fPnxo9+\/fz4xO1E1W9ZJu6fzt6X5MTr3RhjN3zVx43gY\/BR6xG2V26mLHLr5OksPDXeKOP+GcQ5l\/eL+ZVda87+zfg8bAY+i12KtMmAouAiIgAiJQVwKxG2V26uJpMt97w7jjT7hKSfCeM+89+11yOGdvWnrSGO1K01U8ERABERABEaglgdiNMkbR92SZEw6V45oVc3wtinChX7nnGGaGtL2woUi5aVQlvBIRAREQAREQgQoJxG6UKRcGkx29WK4eLtTi61AvvfSSsS0m4SQiIAIiIAIi0MgEamKUAZy7IpserYaXIZMKUSFFQAREQARqQKBmRrkGuigLERABERABEUg1ARnlVFefCt8tAoosAiIgAgkjEItRZncu3h3mWI6+hK8kXjl5KKwIiIAIiIAIJJVALEaZ+eMNGzYYX\/ZgYdfOnTvz6s87xRhiwhGeeMTPG0EeIiAChQjITwREIMUEYjHK8MCw+k81nj592jC6UcI7xbwyxcIvwhOP+BIREAEREAERaDQCsRnlECSvRGF08wn+YXidi4AIiEAXAroQgQYhUBOj3CAspaYIiIAIiIAIdIuAjHK38CmyCIiACFRMQBFF4DECMsqPIZGDCIiACIiACNSHgIxyfbgrVxEQARHIJgFp1S0CMsrdwqfIIiACIiACIlA9AjLK1WOplERABERABLJJoGZa1cwos1vXkSNH3PvKbBbCNcf169dXXdmlS5fasWPHbO7cuVVPWwmKgAiIgAiIQFwEamKUMZLs1LVt2zY7fvy40+XWrVu2Z88emzx5slXTMGPsZ82a5fLQHxEQAREQARFIE4HYjTLbaE6bNs1OnDhhe\/fu7cKGa9xHjBhhhOviWeHF4sWLrVevXhXGVjQREAEREAERqB+B2I1y\/\/79rU+fPgU1xJ9wBQOV4EmPfPDgwfa3f\/u3JYRWEBEQAREQARFIFoHYjTLD1Pfu3bOBAwdGao47\/oSLDFCiox+2PnPmjN2+fbvEWNUIpjREQAREQAREoDoEYjfKly9fNj44MXLkSKMnGxabuWTc8Sdc6Ffu+QsvvGAY961bt5YbVeFFQAREQAREIBEEYjfKaMkHJ5YtW2YswJoyZYoxxMzXoVjktXHjRsOfcJUKq6zHjRvnFo6Va9yHDx9uY8eOtebmZmtqasqM9O7d23r27OmmDirRK6lxsqoXvKVbU+p+f6qz5NQZbTh2YNCgQZWakkTEq4lRRlM+ycinGcMvRU2dOtVY7IV\/pdLS0mIvvviiMWxdSVrTp0+3devW2YIFC2zMmDGZkdGjR9uwYcNs1KhRmdGJ+smqXtItnb893Y\/JqTfa8NbWVlu9enWl5iQR8WpmlKuhLcPd4TeZec8Zo9qvXz+jB+795s2bZz169LDly5cXfd1q9+7dtmLFCtuxY4edO3cuM3LhwgW7dOmSnT9\/PjM6UT\/d0yvZ9Svdkl0\/3H+5ojpLTp3Rhi9ZssS2b99eDXNTtzRSZZRXrVplYU979uzZ9o1vfMPocYfuDI0\/evTIGBonTiG6d+7ccYarvb3d7t69mxlhfv3hw4d2\/\/79zOhE\/WRVL+mWzt+e7sfk1BttOCOmZ8+eLdTkJ94vFqPMSmi\/e5fvvRY6EpY4iaelAopAAgmoSCIgAtkhEItRjpo\/DnuyuefMNRMnO1iliQiIgAiIgAiUTyAWo1x+Maobg9XcDGlXsvCruiVRaiIgApURUCwRaEwCmTTKjVmV0loEREAERCDtBGI3yswVM2dcaE7Z++VuLpJ2uCq\/CIiACIQEdC4CxQjEbpSZKz548KArB1+ICueTucaD1dKslJ4zZ07RV5gILxEBERABERCBLBKI3Sizuce0adOsra3Ncl9P4hp3\/E+dOuW+JFXNL0ZlscKkkwiIgAgki4BKU00CsRtlvv7EV6Bu3LgRWW7c8SccAcJzriUiIAIiIAIi0CgEYjfKfP2JF+z5GlQUVNzxJ1yUv9xEQAREQAREoNYE6pVf7EaZD0TwFSi+BsU2maGiXOOOP+4MXV+7ds2Yh+ZaIgIiIAIiIAKNRCB2owxM3hvmK1F8wcOvtObINe6HDh2yV199laC2Zs0ad9QfERABERABEWg0AvEa5YAmvV927gpXX3ONO71p9rFGOA+i6VQEREAEREAEGoZAzYxywxCVoiIgAiIgAiJQIQEZ5fLBKYYIiIAIiIAIxEKgJkaZd5X3799vzCNHCTt+sfNXLBoqUREQAREQARFICYGaGGUWb\/H+MYu6wjllf+7nllPCLJvFlFYiIAIiIAJ1JxC7UaYHPHjwYDtz5oxedap7dasAIiACIiACSSYQu1GulfI7d+58bHicIXOGzmtVBuWTOAIqkAiIgAikikDsRpmdutixi5274iKD4e3Vq5fxgQs\/JM5Rr1jFRVzpioAIiIAIxEEgdqPMe8fs2MXOXXF9mpF9s5mzvnr1ahyMlKYIJIuASiMCIpBZArEbZeaUZ82a5QDOmzfvsSFmVmN3d\/X10KFD7dGjR3by5EmXj\/6IgAiIgAiIQBoJxG6U2bGL1dUMJ+cT\/AlXKcDx48db3759bdOmTZ1GX\/PJldJUPBGoCwFlKgIi0EEgdqPckUfs\/5mvpqe8ceNGw\/DTIydT9tNmvplziQiIgAiIgAgknUBNjDJD2AxRM1QdJfgRplJY8+fPt6lTp9revXtdEsxj79mzx\/r162czZ850bvn+DB8+3MaOHWvNzc3W1NSUGendu7f17NnTmGuXXk2pqNes1hn3X1Z1K6pXituUtOlGG85HjgYNGpSvuU+Fe02M8uLFi40V2PRgWSHd1tbmerT0bB88eGDbtm2r+jvMV65ccfPMQ4YMKVgR06dPt3Xr1tmCBQtszJgxmZHRo0fbsGHDbNSoUZnRifrJql7SLZ2\/Pd2Pyak32vDW1lZbvXp1wTY\/6Z6xG2V6wGwecvHiRaMHywppXl9qaWlxPVs2FZkxY0ZJnPj+ctjTrsa88e7du23FihW2Y8cOO3fuXGbkwoULdunSJTt\/\/nxmdKJ+sqqXdEvnb69B78dEtim04UuWLLHt27eXZE+SGih2o5yr+M2bN+2pp54yXmPC76233nLDzBhvrgvJqlWrXA+beWOE95AJj3Fm8xDOvbAim3PS55hP7ty54wxXe3u73b17NzPhNkUUAAAQAElEQVTCyMTDhw\/t\/v37mdGJ+smqXtItnb893Y\/JqTfacDp5Z8+ezdfcp8I9dqPsNw\/xNBhW5twbTc67I\/S+c9+DxsAvXLjQrl275nrj3UlfcUVABERABBqAQEJUjN0oYzQZumYCHmPJq0+3b982XmOCAcd3333XMN5cVyKbN2+2Xbt2GXPWDG\/zahQGmQVglaSnOCIgAiIgAiJQDwKxG2WUYtgZI7ly5UpjLnnLli2GkcaActywYYObbyZspYJhZkjbiwxypSQVTwREQAREoF4EqmyU86uBkWQOmJ4zvWU2DMGAcuQ6f0z5iIAIiIAIiEBjEKiZUW4MnNJSBERABERABConIKNcAjsFEQEREAEREIFaEJBRrgVl5SECIiACIiACJRCQUS4BUjaDSCsREAEREIGkEZBRTlqNqDwiIAIiIAINS0BGuWGrPpuKSysREAERSDMBGeU0157KLgIiIAIikCkCNTHKbBjC\/tRsFhIl3f10Y6ZqRMqIwGME5CACItAoBGpilNesWWN9+vSxZcuWdfmgBJuHINpApFFuN+kpAiIgAiJQiEDsRpn9rvl0I1\/v0M5dhapCfiLQWASkrQiIwOMEYjfKj2cpFxEQAREQAREQgSgCsRtlvv7EN0cHDhwYlb\/cREAERCBDBKSKCHSPQOxGmQ9Q7Nmzx5qbm23p0qXdK61ii4AIiIAIiECGCcRilJlHZkW1X2m9fPly69GjR+f3jr27PxKWON3hTHzS8Wmy2ptV391JU3FFQAREQATMxKB2BGIxyizoYkU1K6tLEcISp1K1Mchr1661a9euudXd8+bNc0m9+uqrJsPsUOiPCIiACIhACgjEYpSj9F6\/fr2FvVeGso8dO2Zz586NCl6W2wsvvGDMW\/PqFRH9kDmvYU2cOBEniQiIgAiIgAgEBJJ5WhOjjEGePHmyMbeMwQTF5s2bbd++fcbQNgYat0qEnvCIESPs4sWL5tMmnb179xo9cI5cS0RABERABEQg6QRiN8reaLa3t1uugcQwt7W12bRp0yoeZu7fv7\/bmOTq1au2c+dO05xy0m85lU8EREAERCAfge4a5Xzpdrp7o3njxo1Ot\/AEd4aZCRe6l3o+dOjQzkVkp0+f1pxyqeAUTgREQAREIHEEYjfKtdL4+PHjRs+b\/BjGZqi8X79+NnPmTJzyyvDhw23s2LHula2mpibLivTu3dt69uzpRhGyohN6ZFUv6daUyt+e7sfk1Buv3Y4bN84GDRqUt71Pg0fsRplV1ayKZt63paWlCxOuccefcF08y7xg+DqMcuXKFXv06JENGTIkdH7sfPr06bZu3TpbsGCBjRkz5heSgePo0aNt2LBhNmrUqMzoRP1kVS\/pls7fnu7H5NQbbXhra6utXr36sXY+TQ6xG2VgHD582Oi1+tXRuCGLFi1y7vhzXUxYMObnjDmymvu9995zxrdY3Hz+u3fvthUrVtiOHTvs3LlzmZELFy7YpUuX7Pz585nRifrJql7SLZ2\/Pd2Pyak32vAlS5bY9u3b8zX3qXCviVFmgddLL71kvXr16lyIhVFlqGHlypWPLQDLR27VqlVuzti\/+zx79mz75je\/6d5PnjBhQpdofq45twfdJVDHxZ07d5zhYiHa3bt3LSvCK2IPHz60+\/fve50yccyqXtx30i19vz\/VWXLqjDacDx+dPXu2o2VP7\/+aGGXwMM+LEfUGlSOvLHV32Jq06Wkzn+BfrWIzkYULF9rt27ft0KFDBJGIgAiIgAiIQOIJxG6UMZAYzXybhDAkzfaYhKuUFj1xetyzZs1yPfFNmza53jMPATwMVJqu4qWAgIooAiIgAhkiELtRrhUretz0vOmBI\/Pnz69V1spHBERABERABKpCIBajzKpqFmExb0yvtW\/fvm7nLq5zZcqUKcY8AEa1KhopERFIPwFpIAIi0KAEYjHKDBkzdEyPddmyZfb222\/bxo0buyzSws8LC7galL\/UFgEREAEREIFOArEY5c7UO07oAc+YMaPkFdYdUfRfBEQgiwSkkwiIQFECsRvloiVQABEQAREQAREQAUcgFqPMSmpWVDOv\/KlPfco4z51LDq\/xJ44rkf6IgAiIQHoIqKQiUFUCsRhlhqxZCc288t\/8zd+4Tyj6+eOoI2GJU1XNlJgIiIAIiIAIpIxALEY5ZQxUXBEQAREQgZCAzutGQEa5buiVsQiIgAiIgAh0JRCrUWa3rnDu2G+D2bUIuhIBERABERCB2AmkIoPYjDIGefLkyZ3vJ\/Oe8pw5cwz3VJBRIUVABERABESgxgRiMcrs6DVixAg7ceJE5\/vJ7E\/NNe7411hPZScCIiACIiACiSdQtlEuRaP+\/ftbnz59Hgt69epV547\/Y55yEAEREAEREIEGJxCLUS7EtEePHjZ06NBCQeQnAiIgAiIgAg1JoOZGOZmUVSoREAEREAERqD+B1BtldgJjR7BwlXd4roVl9b\/JVAIREAEREIHSCKTeKLMTGDuC5e4U1tbWZg8ePLADBw6URiKDoaSSCIiACIhAugjEapSnTJliYa913rx5xpzy8uXLu7jT06XHWy10vA89cuRIO3jwoGG0q5Wu0hEBERABERCBOAnEYpQxhFG919zerL8mLHGqoSivW02bNs3oKW\/evLkaSSqNRBFQYURABEQguwRiMcr1xDVz5kzr16+fHT58uJ7FUN4iIAIiIAIiUDaBTBll30u+ffu2nTp1qiQYw4cPt7Fjx1pzc7M1NTVlRnr37m09e\/Z074VLr6bE1yt1lNU6y7JuqrPk\/LZow8eNG2eDBg0qqe1PaqBMGeWJEye6XvLRo0ft8uXLJTGfPn26rVu3zhYsWGBjxozJjIwePdqGDRtmo0aNyoxO1E9W9ZJu6fzt6X5MTr3Rhre2ttrq1atLavuTGihTRnn8+PH26NEjO3nyZMm8d+\/ebStWrLAdO3bYuXPnMiMXLlywS5cu2fnz5zOjE\/WTVb2yqdsvf09Zrbes6pXG+5E2fMmSJbZ9+\/aS2\/8kBkyVUead43A19\/79+62lpaWT68CBA+3evXt269atTrdiJ3fu3HGGq7293e7evZsZgcPDhw\/t\/v37mdGJ+smqXtItnb893Y\/JqTfa8DNnztjZs2eLNfuJ9k+VUV61apX5FdscZ8+e3TlMjXHu1auXXbx4sdMt0eRVOBEQgVQSUKFFIE4CqTLKhUDwkQs+gsFHLwqFk58IiIAIiIAIJJVAZowyH7lgY5Kkgla5REAERCC5BFSypBDIjFHeu3evTZ061bRhSFJuLZVDBERABESgXAKZMcrlKq7wIiACIiAC2SaQRu1klNNYayqzCIiACIhAJgnIKGeyWqWUCIiACIhAGgkUN8pp1EplFgEREAEREIEUEpBRTmGlqcgiIAIiIALZJNCoRjmbtSmtREAEREAEUk1ARjnV1afCi4AIiIAIZImAjHKWalO6iIAIiIAIpJqAjHKqq0+FFwEREAERyBIBGeUs1WY2dZFWIiACItAwBGSUG6aqpagIiIAIiEDSCcgoJ72GVL5sEpBWIiACIhBBQEY5AoqcREAEREAERKAeBGSU60FdeYpANglIKxEQgW4SkFHuJkBFFwEREAEREIFqEZBRrhZJpSMCIpBNAtJKBGpIoOGN8oQJE+zpp5+uIfLaZIVO06dPz5xuWdWLu0K6QSFdojpLV32lobQNb5QnTpxoffv2TUNdlVVGdMIocywrYsIDo08W9QK7dINCuiTFdVYUdJZ1K6p8HQM0vFGG\/dixY23cuHGZkkGDBqGaZU23rOrF\/Sfd0vcbVJ0lr858nbgGMIV\/GtYoX79+3c6cOeOq7LOf\/ay1trZmSlavXp1J3bKqF\/efdEvfb1B1lrA662jHqRPadtp41wim7E9DG+W1a9fakiVLJGKge0D3gO6BDN0DtO0yyil7GqG4VBpPVJIzbtRAHMRB94DugSzcA7TttPFplIiechrVUJlFQAREQAREIP0EZJTTX4fSQAREQAREICMEGsYoZ6S+pIYIiIAIiECGCcgoZ7hypZoIiIAIiEC6CMgop6u+ckqrSxEQAREQgSwRyLxRXrp0qb3xxhudwnWxCty5c2dneB93\/\/791tLSUixqovzRY\/369YkqUzmFmTt3rh0+fNieffbZotHQ1deVP6apzrgvfbk5pqns\/C4oL+X2gj7FKi3tdcb9eezYsc62An2K6Zw0f8rs6wxd0KlYGcM4Pi71z31QLK78ixPItFGmYZgzZ45t3LjRPvGJT9iuXbuM60I3HjdWr1697Pjx4y4O8ZDZs2fb5cuXixNNSAiM8ciRIxNSmvKKQWgM8cKFC61Hjx5cFpS01xn36bx589z9yb3GOQq\/+uqriX8QhD3lpLyUm\/LzO+McvXCPEuKl+Xfm788TJ064dmLZsmU2ePBgw2BF6ZtEN9oIykzZqTd0Yd+GRmgfk1gfvkyZNcr86KdNm2bt7e22d+9ep+\/mzZvd9YwZM9x11J\/+\/ftbnz597OrVq1HeiXdDb55ap0yZkviy5isgjfmmTZuMRjtfmNA97XXGR1Ha2tqM+xO9ePjbs2eP9evXz2bOnIlTYoW94\/m9UF7KTUHRA334\/XE\/4pYraa+zF154wal04MABd3zzzTft4MGDzjBjsJ1jgv9QRrZ25Z1kyk5Rt27dardv37bx48dzGSlpr7dIpRLmmFmj7G+e06dPd0HONU+H3JRdPD64GDp0qD169MhOnjz5gUt6DjSA9FpoJBkdePDgQXoK\/0FJMcj0shipQD5wLnhIR53lV2H+\/PmGhCGuXLni7sPQLYnnPPA+99xznQ++vow3btzwp5HHtNfZqlWrDL29QUPJIUOGcEiFUG7Kjx6+wL7N9NdRx7TXW5ROSXPLrFHm5gH2zZs3OXQRhkS9fxePjgueEvk6Cj21tM2X0FNhmJ0fG416hzqp+08vi6G0sLEopkSa6yyfbpMmTXJD91H3b744SXHn4XDEiBHGQyH3ZFS5slZnPOTn9jyj9E6yW27vP6qsWau3KB3r7ZZZo1wp2IEDB7oeCj1NjAO9NtKiB0pjw7kkWQSyVmfcZwz9MpR46tSpZMHOKU3UJUPujEYxKhXlj1tW6oy6YrqIh3j08sPZnKdFGJ2iA8KUVzicHVX+rNRblG5JcZNRzqkJhhGnTp3aORzHkz7zZWmY38tRpWEus1Zna9ascfPJ3Hfcf2mqSBYJsZiSOWVGPfKVPSt1Rv0wOsUDPHPKGzZsMBjk0zuJ7tQT5acDwghHocVqWam3JNaDL5OMsidR4MhQMPPMaZozKqBOQ3iltc5oEJubm91nRJmvTVNlYYxYvdve3v7YHHkpeiSnzkop7eNhDh065BZKFVpI+nis5LjwgHH06FHj\/qMuSy1Z2uutVD1rFS6zRpkbBYgDBgzg0EUwsN6\/i4cuRKCOBBrZINcRu7IWgUQRyKxRvnXrlt27d8943SQkzvW1a9eM1YehO+d+Vx\/3iAAABmFJREFUfojGkWsvflHYW2+95Z10TAiBrNQZ9xw9lNbW1s6pk4QgLloMelXl9JCzUGfUF3PJ6OIB+dXLxVae+\/C1Pob5UWdsFsJ8cujOaGC+Tgu6ojO6h3HUPoY0un+eWaPsh2LYQMPfeBxp+NglKgpdVBxWVbKJBYY8bcOJUTpmzS0LdcYmDtyXaTTI\/vdRzpB1FuqMNoR1JosWLer8SS1evNidp2GxF20ZdTZr1qzOHfMw1JMnT7Z8i72yUG+ughL+J7NGGe4sYPC7C7G6kIUM+\/bt69IT4akPITySG4dVlRhkFjjgL6k\/AeoL8SVJc51h1HiVhtf0li9f3rllI\/crgsH2eibxyGs0bPLCwy\/lDeXIkSOdDT71hXgd0lxn6IBR4yEKI+Z1hsPLL78cOQpHnKQJbRptG20cOnD\/0T6GryNSZ4gve\/LqzZcsO8cnsqNKtCbcRKws9MJ1GJIbEwndCOPDc8z1D8Mm9Zzhed5XDn9gSS1rvnJRdnRAlzAM9YGEbmmtM3RDR+6zKIFBqGfSzilfVLlxQy\/0o8zUF8K5l7TWmS8\/hpk3NdAVYRU2vUnvn4YjdULZvVAnYbnxR0I3wvjwHHP9w7A6L59A5o1y+UgUQwREQAREQATqQwCjXJ+clasIiIAIiIAIiEAXAjLKXXDoQgREQAREQATqRyC7Rrl+TJWzCIiACIiACFREQEa5ImyKJAIiIAIiIALVJyCjXH2mcaaotEVABERABDJMQEY5w5Ur1URABERABNJFQEY5XfWVzdI2iFZsFMKGGmzUUEjYMITd59gGkV2W6o3Hl5sylVIWwrPjVRLKXkp5FUYEkkRARjlJtaGyZJoAG2mwoQYbLiDLli2zBw8e2PHjx41rL2zIwQYNbEzBBhX1hsL2kez8RJlKKQt6futb3zK2p8VAlxJHYURABH5BQEb5Fxz0VwSqTSAT6dE7Hjx4sG3ZsqUsffiMIR+EYRvOsiIqsAg0OAEZ5Qa\/AaR+MglgDMPha\/Yf5gs9X\/\/61zv3x\/b+hA2Hw7nO1Yoh8TAM6eWGyb3mq0DTpk0zesn0fr0\/w9LkHaaXmyfbTR49etTY11u9ZU9ORxEoTkBGuTgjhRCBRBCgx9rU1OSGuvm4yu3bt42PCGA4uWb4m6HwOXPmGIbTFxoDzIcTNm7c6OIybE5auPswUceJEycaX0I6ffp0p\/fcuXNtyZIlduLECZcWefLRl9w8iXDy5EkOpt6yw6A\/IlASARnlkjApkAjUnwDzz34YmZ7oxYsXjW\/f7tmzx7imhG+99RYHGzBggDtinPksJEbUz0\/T6z148KDxZafcHq6L9MEfn8bNmzc\/cLHOdH0+eDDXHDX\/fevWLWMIe+DAgQSTiIAIlEBARrkESAoiAkkggIHD0JVTlvHjx7vgoRHFgV4sRp6P2nMdJfhh9K9cudLpTTzc6KEX62nzoEAefNKQofDORJJ3ohKJQGIIyCgnpipUEBGIh0CPHj3cMHc4B7xp0ybDWBbKMaqHSy+bFeRtbW2up+3TLGagC+UjPxEQgV8SkFH+JQudiUAmCdBbZR6Z+d9c4fWrfErfuHEjn5fxDV2fFvPYDIXLMOfFVR8P5ZpKAjLKqaw2FVoESiPAsDU95UmTJnWJwFwzK6gLzSlfvXrViDt06NAucXMvtm7d6lZo0\/MOh6k5x42HAoayc+PpWgRE4HECMsqPM5GLCGSGAIu72tvbLVwdjbF88cUXjdXbvE+cT1m\/wMsv+CIcRpwha45cI36VNgvPQuPbv39\/69OnjxXqcRNfIgJlEMh8UBnlzFexFGx0Agw1s\/qaxVkYVF5hovc6e\/bszlXbUYy8QZ8wYUKnNyutic8rWKSFkC7p5w6F+975gQMHOuPrRAREoDABGeXCfOQrArER8Iumco0ZGWL8wteMMKy5RpR4YRjiYUhxIz7XXgjr54A5kp73K3TkHWVeqWK424cjbdIIhfS9P0d647w\/febMGUNP3CQiIAJ5CATOMsoBDJ2KgAh0JYABZvh7xowZXT2KXM2cOdMNXauXXASUvEUgh4CMcg4QXYqACHQlwIYl7AAWziN3DdH1im01n3\/+edu2bZt6yV3R6EoEihLIkFEuqqsCiIAIVECA4WfeTabXXEp0wtOzZii9lPAKIwIi8EsCMsq\/ZKEzERABERABEagrgf8PAAD\/\/+0LRREAAAAGSURBVAMAjiT4A8HMflUAAAAASUVORK5CYII=","height":233,"width":388}}
%---
%[output:9ed8832b]
%   data: {"dataType":"text","outputData":{"text":"\nPitch response performance:\n","truncated":false}}
%---
%[output:23a76026]
%   data: {"dataType":"text","outputData":{"text":"Initial pitch: -10.00 degrees\n","truncated":false}}
%---
%[output:69465b8b]
%   data: {"dataType":"text","outputData":{"text":"Settling band: +\/- 0.200 degrees\n","truncated":false}}
%---
%[output:704bc0cb]
%   data: {"dataType":"text","outputData":{"text":"Settling time: 0.5780 seconds\n","truncated":false}}
%---
%[output:30433e05]
%   data: {"dataType":"error","outputData":{"errorType":"runtime","text":"Error using exportgraphics\nThe value of 'destination' is invalid. Unable to create output file '..\/Images\/lqr_pitch_response.png', No such file or directory."}}
%---
