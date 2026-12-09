function add_payload(model)
% Editable lumped load. Offset is an assumed location in the tool link frame.
workspace=get_param(model,'ModelWorkspace');
assignin(workspace,'payloadKg',0);
assignin(workspace,'gripperMassKg',0);
assignin(workspace,'loadOffsetM',[0.033 -0.08 0.05]);
block=[model '/tool/Gripper and payload'];
if getSimulinkBlockHandle(block)==-1
    add_block('sm_lib/Body Elements/Inertia',block,'Mass','payloadKg+gripperMassKg', ...
        'MassUnits','kg','CenterOfMass','loadOffsetM','CenterOfMassUnits','m', ...
        'MomentsOfInertia','[0 0 0]','ProductsOfInertia','[0 0 0]');
    from=get_param([model '/tool/ReferenceFrame'],'PortHandles');
    to=get_param(block,'PortHandles');
    add_line([model '/tool'],from.RConn(1),to.RConn(1),'autorouting','on');
end
end
