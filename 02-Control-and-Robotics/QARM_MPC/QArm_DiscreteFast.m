function x_next = QArm_DiscreteFast(x,u)
%#codegen
Nsub = 40;
x_next = QArm_DiscreteModel(x,u,Nsub);
end