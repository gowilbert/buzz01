package org.firstinspires.ftc.teamcode.data;

public enum Alliance {
    RED("red_01"),
    BLUE("blue");

    private String className;
    Alliance(String className){
        this.className = className;
    }

    public String getClassName(){
        return className;
    }
}