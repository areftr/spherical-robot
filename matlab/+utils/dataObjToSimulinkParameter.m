function simulinkParameter = dataObjToSimulinkParameter(dataObj)
dataStruct = utils.dataObjToStruct(dataObj);
simulinkParameter = Simulink.Parameter(dataStruct);
end