using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class Kontrola2 : MonoBehaviour
{
    public Rigidbody rb;

    private Vector3 forward;
    private Vector3 forward_w;
    private Vector3 left;
    private Vector3 left_w;

    private Vector3 F1; // force vector
    private Vector3 F2;
    private Vector3 F3;
    private Vector3 F4;

    private Vector3 F_M_1; // torque vector
    private Vector3 F_M_2;
    private Vector3 F_M_3;
    private Vector3 F_M_4;

    private float F1m; // force magnitude for propellers
    private float F2m;
    private float F3m;
    private float F4m;

    private Vector3 h1;
    private Vector3 h2;
    private Vector3 h3;
    private Vector3 h4;

    private float r;

    private Vector3 pr1; // handles relative to object coordinate system
    private Vector3 pr2;
    private Vector3 pr3;
    private Vector3 pr4;

    private Vector3 pr1_w; // handles relative to world coordinate system
    private Vector3 pr2_w;
    private Vector3 pr3_w;
    private Vector3 pr4_w;

    private Vector3 v_map_1; // preslikava vektorja hitrosti na osi propelerjev
    private Vector3 v_map_2;
    private Vector3 v_map_3;
    private Vector3 v_map_4;

    private float v_scalar_1; // skalarna vrednost hitrosti na oseh propelerjev
    private float v_scalar_2;
    private float v_scalar_3;
    private float v_scalar_4;

    private float omega_scalar_1;
    private float omega_scalar_2;
    private float omega_scalar_3;
    private float omega_scalar_4;

    private Vector3 v_r; // relative velocity
    private Vector3 omega_r; // relative angular velocity
    private Vector3 height;

    public float velocity_control;

    private Transform t;

	private float error_prior1; // PID prop1
	private float integral_prior1;
	private float error1;
	private float desired_value1;
	private float actual_value1;
	private float integral1;
	private float derivative1;
	private float output1;
	private float bias1;
	public float Kp=0.002f;
	public float Ki=0.0f;
	public float Kd=0.005f;
	public float Kp_r=0.0f;
	public float Ki_r=0.0f;
	public float Kd_r=0.0f;
	public float output_attenuation=0.001f;

	private float error_prior2; // PID prop2
	private float integral_prior2;
	private float error2;
	private float desired_value2;
	private float actual_value2;
	private float integral2;
	private float derivative2;
	private float output2;
	private float bias2;

	private float error_prior3; // PID prop 3
	private float integral_prior3;
	private float error3;
	private float desired_value3;
	private float actual_value3;
	private float integral3;
	private float derivative3;
	private float output3;
	private float bias3;

	private float error_prior4; // PID prop 4
	private float integral_prior4;
	private float error4;
	private float desired_value4;
	private float actual_value4;
	private float integral4;
	private float derivative4;
	private float output4;
	private float bias4;

	private float error_prior5; // PID all props height
	private float integral_prior5;
	private float error5;
	private float desired_value5;
	private float actual_value5;
	private float integral5;
	private float derivative5;
	private float output5;
	private float bias5;
	public float Kp5=0.4f;
	public float Ki5=0.1f;
	public float Kd5=0.0f;

	private double cur_time;
    private double last_time;
    private float dt;
    public float wind;

    private Vector3 wind_vec;
    private string s;

    void Start()
    {
        rb = GetComponent<Rigidbody>();
        t = gameObject.transform;
        r=0.5f;
        forward=new Vector3(1.0f,0.0f,0.0f);
        left=new Vector3(0.0f,0.0f,1.0f);
		pr1=new Vector3(r,0.0f,r); // rocice propelerja
		pr2=new Vector3(r,0.0f,-r);
		pr3=new Vector3(-r,0.0f,r);
		pr4=new Vector3(-r,0.0f,-r);
		height=new Vector3(0.0f,0.2f,0.0f);
		wind_vec=new Vector3(1.0f,0.0f,0.0f);

		/*F1m=9.82f/4;
		F2m=9.82f/4;
		F3m=9.82f/4;
		F4m=9.82f/4;*/
		desired_value1=0;
		desired_value2=0;
		desired_value3=0;
		desired_value4=0;
		desired_value5=0;
		bias1=0;
		bias2=0;
		bias3=0;
		bias4=0;
		bias5=9.82f/4;
    }

    void FixedUpdate()
    {	
    	desired_value1=0;
		desired_value2=0;
		desired_value3=0;
		desired_value4=0;
		desired_value5=0;

    	if (Input.GetKey("up"))
        {
            desired_value3-=velocity_control;
            desired_value4-=velocity_control;
            desired_value1-=velocity_control;
            desired_value2-=velocity_control;
        }
        if (Input.GetKey("down"))
        {
            desired_value3+=velocity_control;
            desired_value4+=velocity_control;
            desired_value1+=velocity_control;
            desired_value2+=velocity_control;
        }
        if (Input.GetKey("left"))
        {
            desired_value3-=velocity_control;
            desired_value4+=velocity_control;
            desired_value1-=velocity_control;
            desired_value2+=velocity_control;
        }
        if (Input.GetKey("right"))
        {
            desired_value3+=velocity_control;
            desired_value4-=velocity_control;
            desired_value1+=velocity_control;
            desired_value2-=velocity_control;
        }
        if (Input.GetKey("space"))
        {
            desired_value5+=velocity_control;
        }
        if (Input.GetKey("c"))
        {
            desired_value5-=velocity_control;
        }
        if (Input.GetKey("k"))
        {
            desired_value3+=velocity_control*4.0f;
            desired_value4-=velocity_control*4.0f;
            desired_value1-=velocity_control*4.0f;
            desired_value2+=velocity_control*4.0f;
        }
        if (Input.GetKey("j"))
        {
            desired_value3-=velocity_control*4.0f;
            desired_value4+=velocity_control*4.0f;
            desired_value1+=velocity_control*4.0f;
            desired_value2-=velocity_control*4.0f;
        }


    	pr1_w=t.TransformDirection(pr1); // vektorji usmerjenosti osi
    	pr2_w=t.TransformDirection(pr2);
    	pr3_w=t.TransformDirection(pr3);
    	pr4_w=t.TransformDirection(pr4);

    	forward_w=t.TransformDirection(forward);
    	left_w=t.TransformDirection(left);

    	h1=t.position+t.TransformDirection(pr1+height); // rocice (oprijemalisca sile)
    	h2=t.position+t.TransformDirection(pr2+height);
    	h3=t.position+t.TransformDirection(pr3+height);
    	h4=t.position+t.TransformDirection(pr4+height);

		v_r = t.InverseTransformDirection(rb.velocity);

		v_map_1 = Vector3.Project(rb.velocity,pr1_w); // mapirani vektor hitrosti izgleda manjši ob večji nagnjenosti
		v_map_2 = Vector3.Project(rb.velocity,pr2_w);
		v_map_3 = Vector3.Project(rb.velocity,pr3_w);
		v_map_4 = Vector3.Project(rb.velocity,pr4_w);

		v_scalar_1 = -Vector3.Dot(v_map_1,pr1_w)*v_map_1.magnitude;
		v_scalar_2 = -Vector3.Dot(v_map_2,pr2_w)*v_map_2.magnitude;
		v_scalar_3 = -Vector3.Dot(v_map_3,pr3_w)*v_map_3.magnitude;
		v_scalar_4 = -Vector3.Dot(v_map_4,pr4_w)*v_map_4.magnitude;

		Vector3 omega = transform.InverseTransformDirection(rb.angularVelocity);

		omega_scalar_1 = -omega.z-omega.x;
		omega_scalar_2 =  omega.z-omega.x;
		omega_scalar_3 = -omega.z+omega.x;
		omega_scalar_4 = +omega.z+omega.x;

		cur_time=Time.realtimeSinceStartup;
		dt=(float)cur_time-(float)last_time;
		last_time=cur_time;

		Debug.DrawLine(h1,h1+v_map_1,Color.blue); // MODRO: projicirani vektorji hitrosti
		Debug.DrawLine(h2,h2+v_map_2,Color.blue);
		Debug.DrawLine(h3,h3+v_map_3,Color.blue);
		Debug.DrawLine(h4,h4+v_map_4,Color.blue);

		// PIDs for speed correction

		actual_value1=v_scalar_1;
		error1=desired_value1-actual_value1;
		integral1=integral_prior1+error1*dt;
		derivative1=(error1-error_prior1)/dt;
		output1=(Kp*error1+Ki*integral1+Kd*derivative1+bias1)*output_attenuation;
		error_prior1=error1;
		integral_prior1=integral1;

		actual_value2=v_scalar_2;
		error2=desired_value2-actual_value2;
		integral2=integral_prior2+error2*dt;
		derivative2=(error2-error_prior2)/dt;
		output2=(Kp*error2+Ki*integral2+Kd*derivative2+bias2)*output_attenuation;
		error_prior2=error2;
		integral_prior2=integral2;

		// PIDs for rotational velocity correction

		actual_value3=omega_scalar_1;
		error3=0-actual_value3;
		integral3=integral_prior3+error3*dt;
		derivative3=(error3-error_prior3)/dt;
		output3=(Kp_r*error3+Ki_r*integral3+Kd_r*derivative3+bias3);
		error_prior3=error3;
		integral_prior3=integral3;

		actual_value4=omega_scalar_2;
		error4=0-actual_value4;
		integral4=integral_prior4+error4*dt;
		derivative4=(error4-error_prior4)/dt;
		output4=(Kp_r*error4+Ki_r*integral4+Kd_r*derivative4+bias4);
		error_prior4=error4;
		integral_prior4=integral4;

		actual_value5=rb.velocity.y;
		error5=desired_value5-actual_value5;
		integral5=integral_prior5+error5*dt;
		derivative5=(error5-error_prior5)/dt;
		output5=Kp5*error5+Ki5*integral5+Kd5*derivative5+bias5;
		error_prior5=error5;
		integral_prior5=integral5;

		F1m=Mathf.Clamp((output1+output3+output5),0,25); // Force magnitude
		F2m=Mathf.Clamp((output2+output4+output5),0,25);
		F3m=Mathf.Clamp((-output2-output4+output5),0,25);
		F4m=Mathf.Clamp((-output1-output3+output5),0,25);

		F1=t.up.normalized*F1m; // vektorji sile
    	F2=t.up.normalized*F2m;
    	F3=t.up.normalized*F3m;
    	F4=t.up.normalized*F4m;

    	F_M_1=left_w.normalized*F1m; // vektorji momenta
    	F_M_2=-left_w.normalized*F2m;
    	F_M_3=left_w.normalized*F3m;
    	F_M_4=-left_w.normalized*F4m;

		rb.AddForceAtPosition(F1, h1);
		rb.AddForceAtPosition(F2, h2);
		rb.AddForceAtPosition(F3, h3);
		rb.AddForceAtPosition(F4, h4);

		Debug.DrawLine(h1,h1+F1,Color.red); // RDEČE: Vektorji sile potiska
		Debug.DrawLine(h2,h2+F2,Color.red);
		Debug.DrawLine(h3,h3+F3,Color.red);
		Debug.DrawLine(h4,h4+F4,Color.red);

		rb.AddForceAtPosition(F_M_1, h1);
		rb.AddForceAtPosition(F_M_2, h2);
		rb.AddForceAtPosition(F_M_3, h3);
		rb.AddForceAtPosition(F_M_4, h4);

		Debug.DrawLine(h1,h1+F_M_1,Color.green); //ZELENO: Vektorji momenta
		Debug.DrawLine(h2,h2+F_M_2,Color.green);
		Debug.DrawLine(h3,h3+F_M_3,Color.green);
		Debug.DrawLine(h4,h4+F_M_4,Color.green);



		//Debug.Log("p1:"+Kp*error1+"p2:"+Kp*error2+"p3:"+Kp*error3+"p4:"+Kp*error4);
		//Debug.Log("i1:"+Ki*integral1+"i2:"+Ki*integral2+"i3:"+Ki*integral3+"i4:"+Ki*integral4);
		//Debug.Log("d1:"+Kd*derivative1+"d2:"+Kd*derivative2+"d3:"+Kd*derivative3+"d4:"+Kd*derivative4);

		rb.AddForceAtPosition(wind_vec*wind, transform.position);
		Debug.DrawLine(transform.position,transform.position+wind_vec*wind,Color.green);
    }

	void OnGUI()
	{
		s = "1Kp:"+Kp*error1+"\n"+"1Ki:"+Ki*integral1+"\n"+"1Kd:"+Kd*derivative1+"\n"+"2Kp:"+Kp*error2+"\n"+"2Ki:"+Ki*integral2+"\n"+"2Kd:"+Kd*derivative2+"\n";
	  GUI.Label(new Rect(0,0,500,500),s);
	}
}

