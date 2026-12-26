function yout = poolDataLIST(xin,ahat,nVars,polyorder,usesine)
% Copyright 2015, All Rights Reserved
% Code by Steven L. Brunton
% For Paper, "Discovering Governing Equations from Data: 
%        Sparse Identification of Nonlinear Dynamical Systems"
% by S. L. Brunton, J. L. Proctor, and J. N. Kutz

n = size(xin,1);

ind = 1;
% poly order 0
% yout{ind,1} = ['1'];
% ind = ind+1;

% poly order 1
if(polyorder>=1)
    for i=1:nVars
        yout(ind,1) = xin(i);
        ind = ind+1;
    end
end

if(polyorder>=2)
    % poly order 2
    for i=1:nVars
        for j=i:nVars
            yout{ind,1} = [xin{i},xin{j}];
            ind = ind+1;
        end
    end
end

if(polyorder>=3)
    % poly order 3
    for i=1:nVars
        for j=i:nVars
            for k=j:nVars
                yout{ind,1} = [xin{i},xin{j},xin{k}];
                ind = ind+1;
            end
        end
    end
end

if(polyorder>=4)
    % poly order 4
    for i=1:nVars
        for j=i:nVars
            for k=j:nVars
                for l=k:nVars
                    yout{ind,1} = [xin{i},xin{j},xin{k},xin{l}];
                    ind = ind+1;
                end
            end
        end
    end
end

if(polyorder>=5)
    % poly order 5
    for i=1:nVars
        for j=i:nVars
            for k=j:nVars
                for l=k:nVars
                    for m=l:nVars
                        yout{ind,1} = [xin{i},xin{j},xin{k},xin{l},xin{m}];
                        ind = ind+1;
                    end
                end
            end
        end
    end
end

% if(usesine)
%     for k=1:10;
%         yout{ind,1} = ['sin(',num2str(k),'*yin)'];
%         ind = ind + 1;
%         yout{ind,1} = ['cos(',num2str(k),'*yin)'];
%         ind = ind + 1;
%     end
% end

if(usesine)
    for i=1:nVars
        yout{ind,1} = ['sin(',xin{i},')'];
        ind = ind + 1;
        % yout{ind,1} = ['cos(*yin)'];
        % ind = ind + 1;
    end
end

output = yout;
newout(1) = {''};
for k=1:length(xin)-1
    newout{1,1+k} = [xin{k},'dot'];
end
% newout = {'','xdot','ydot','udot'};
for k=1:size(ahat,1)
    newout(k+1,1) = output(k);
    for j=1:length(xin)-1
        newout{k+1,1+j} = ahat(k,j);
    end
end
newout