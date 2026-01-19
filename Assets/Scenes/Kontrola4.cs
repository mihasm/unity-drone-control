using System;
using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class Kontrola4 : MonoBehaviour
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

    private Vector3 v_map_x; // preslikava vektorja hitrosti
    private Vector3 v_map_z;

    private float v_scalar_x; // skalarna vrednost hitrosti
    private float v_scalar_z;

    private Vector3 v_r; // relative velocity
    private Vector3 acceleration;
    private Vector3 v_r_last;
    private Vector3 omega_r; // relative angular velocity
    private Vector3 omega;
    private Vector3 height;

    public float velocity_control=1.0f;

    private Transform t;

	private float desired_value1;
	private float output1;

	private float desired_value2;
	private float output2;

	private float desired_value3;
	private float output3;

	private float desired_value4;
	private float output4;

	private float desired_value5;
	private float output5;

	private float desired_value6;
	private float output6;

	public float Kp=5.0f;
	public float Ki=8.0f;
	public float Kd=0f;

	public float Kp_r=0.005f;
	public float Ki_r=0.0f;
	public float Kd_r=0.003f;
	
	public float output_attenuation=1.0f;

	public float Kp5=0.5f;
	public float Ki5=0.2f;
	public float Kd5=0.0f;

	public float Kp6=0.05f;
	public float Ki6=0.4f;
	public float Kd6=0.0f;

	private double cur_time;
    private double last_time;
    private float dt;

    public float wind;
    private Vector3 wind_vec;
    
    private Vector3 imu_rotation;
    private Vector3 imu_velocity;
    private Vector3 imu_velocity_global;
    private Vector3 imu_position;

    private KalmanFilter filter1;
    private KalmanFilter filter2;
    private KalmanFilter filter3;
    private KalmanFilter filter4;
    private KalmanFilter filter5;
    private KalmanFilter filter6;

    private float A_pos, H_pos, Q_pos, R_pos, P_pos, x_pos;
    private float A_rot, H_rot, Q_rot, R_rot, P_rot, x_rot;

    private PID_regulator pid1;
    private PID_regulator pid2;
    private PID_regulator pid3;
    private PID_regulator pid4;
    private PID_regulator pid5;
    private PID_regulator pid6;

    private Averaging_filter averaging1;
    private Averaging_filter averaging2;
    private Averaging_filter averaging3;
    private Averaging_filter averaging4;
    private Averaging_filter averaging5;
    private Averaging_filter averaging6;

    void Start()
    {
        rb = GetComponent<Rigidbody>();
        t = gameObject.transform;
        
        forward=new Vector3(1.0f,0.0f,0.0f);
        left=new Vector3(0.0f,0.0f,1.0f);

        r=0.5f;
		pr1=new Vector3(r,0.0f,r); // rocice propelerja
		pr2=new Vector3(r,0.0f,-r);
		pr3=new Vector3(-r,0.0f,r);
		pr4=new Vector3(-r,0.0f,-r);
		height=new Vector3(0.0f,0.2f,0.0f); // visina propelerja

		wind_vec=new Vector3(1.0f,0.0f,0.0f);

		desired_value1=0;
		desired_value2=0;
		desired_value3=0;
		desired_value4=0;
		desired_value5=0;
		desired_value6=0;

		last_time=Time.fixedTime-0.02;

		A_pos=0.8f; //factor of real value to previous real value
		// double B = 0; //factor of real value to real control signal
		H_pos=1f; // measurement
		Q_pos=10f;//Process noise. 
		R_pos=0.5f; //assumed environment noise
		P_pos=0.0f; // zacetni vrednosti
		x_pos=0.0f; // zacetni vrednosti

		A_rot=1f; //factor of real value to previous real value
		// double B = 0; //factor of real value to real control signal
		H_rot=0.5f; // measurement
		Q_rot=5f;//Process noise. 
		R_rot=0.2f; //assumed environment noise
		P_rot=0.0f; // zacetni vrednosti
		x_rot=0.0f; // zacetni vrednosti

		filter1 = new KalmanFilter(A_pos,H_pos,Q_pos,R_pos,P_pos,x_pos);
		filter2 = new KalmanFilter(A_pos,H_pos,Q_pos,R_pos,P_pos,x_pos);
		filter3 = new KalmanFilter(A_pos,H_pos,Q_pos,R_pos,P_pos,x_pos);
		filter4 = new KalmanFilter(A_rot,H_rot,Q_rot,R_rot,P_rot,x_rot);
		filter5 = new KalmanFilter(A_rot,H_rot,Q_rot,R_rot,P_rot,x_rot);
		filter6 = new KalmanFilter(A_rot,H_rot,Q_rot,R_rot,P_rot,x_rot);

		pid1 = new PID_regulator(Kp,Ki,Kd);
		pid2 = new PID_regulator(Kp,Ki,Kd);
		pid3 = new PID_regulator(Kp_r,Ki_r,Kd_r);
		pid4 = new PID_regulator(Kp_r,Ki_r,Kd_r);
		pid5 = new PID_regulator(Kp5,Ki5,Kd5,9.81f/4);
		pid6 = new PID_regulator(Kp6,Ki6,Kd6);

		averaging1 = new Averaging_filter(25);
		averaging2 = new Averaging_filter(25);
		averaging3 = new Averaging_filter(25);
		averaging4 = new Averaging_filter(25);
		averaging5 = new Averaging_filter(25);
		averaging6 = new Averaging_filter(25);
    }

    void FixedUpdate()
    {	
    	get_dt();

		get_IMU_data();

		calculate_stuff_from_imu_data();

		get_propeller_positions();

		get_translational_velocity();

		calculate_PIDs();

		add_forces();

		add_wind();
    }

    private string string_imu;

	void OnGUI()
	{	
        // Make a background box
        GUI.Box(new Rect(10,10,100,90), "some text");

        if(GUI.Button(new Rect(20,40,80,20), "Reset IMU"))
        {
            reset_IMU();
        }

        string_imu = "IMU"+"\npos:"+imu_position+"\nrot:"+imu_rotation+"\nvel:"+imu_velocity;
        GUI.Box(new Rect(120,10,150,90), string_imu);
	}

	void get_dt() {
		cur_time=Time.fixedTime;
		dt=(float)cur_time-(float)last_time;
		last_time=cur_time;
	}

	void reset_IMU() {
		imu_rotation = new Vector3(0,0,0);
		imu_position = new Vector3(0,0,0);
		imu_velocity = new Vector3(0,0,0);
	}

	void apply_gaussian_noise() {
		acceleration.x=acceleration.x+RandomGaussian(-1.5f,1.5f);
		acceleration.y=acceleration.y+RandomGaussian(-1.5f,1.5f);
		acceleration.z=acceleration.z+RandomGaussian(-1.5f,1.5f);
		omega.x=omega.x+RandomGaussian(-0.1f,0.1f);
		omega.y=omega.y+RandomGaussian(-0.1f,0.1f);
		omega.z=omega.z+RandomGaussian(-0.1f,0.1f);
	}

	void apply_kalman_filter() {
		acceleration.x = filter1.Output(acceleration.x);
		acceleration.y = filter2.Output(acceleration.y);
		acceleration.z = filter3.Output(acceleration.z);

		omega.x = filter4.Output(omega.x);
		omega.y = filter5.Output(omega.y);
		omega.z = filter6.Output(omega.z);
	}

	void apply_averaging_filter() {

		acceleration.x = averaging1.Average(acceleration.x);
		acceleration.y = averaging2.Average(acceleration.y);
		acceleration.z = averaging3.Average(acceleration.z);

		omega.x = averaging4.Average(omega.x);
		omega.y = averaging5.Average(omega.y);
		omega.z = averaging6.Average(omega.z);
	}

	void get_IMU_data() {
		v_r = t.InverseTransformDirection(rb.velocity); // vektor relativne hitrosti
		acceleration = (v_r - v_r_last) / dt;
		v_r_last = v_r;

		omega = transform.InverseTransformDirection(rb.angularVelocity);
		//omega[rad/s], acceleration[m/s^2]

		apply_gaussian_noise();
		apply_kalman_filter();
		//apply_averaging_filter();
	}

	void calculate_stuff_from_imu_data() {
		imu_rotation = Mathf.Rad2Deg*omega*dt+imu_rotation;
		imu_rotation = new Vector3(normalize_angle(imu_rotation.x),normalize_angle(imu_rotation.y),normalize_angle(imu_rotation.z));

		imu_velocity = acceleration*dt+imu_velocity;
		imu_velocity_global = imu_velocity;
		
		imu_velocity_global = Quaternion.AngleAxis(imu_rotation.x, Vector3.forward) * imu_velocity_global;
		imu_velocity_global = Quaternion.AngleAxis(imu_rotation.y, Vector3.up) * imu_velocity_global;
		imu_velocity_global = Quaternion.AngleAxis(imu_rotation.z, Vector3.left) * imu_velocity_global;
		imu_position = imu_velocity_global*dt+imu_position;
	}

	void get_propeller_positions () {
		pr1_w=t.TransformDirection(pr1); // vektorji pozicije propelerjev
    	pr2_w=t.TransformDirection(pr2);
    	pr3_w=t.TransformDirection(pr3);
    	pr4_w=t.TransformDirection(pr4);

    	h1=t.position+t.TransformDirection(pr1+height); // rocice (oprijemalisca sile)
    	h2=t.position+t.TransformDirection(pr2+height);
    	h3=t.position+t.TransformDirection(pr3+height);
    	h4=t.position+t.TransformDirection(pr4+height);
	}

	void get_translational_velocity() {
		forward_w=t.TransformDirection(forward); // vektorji usmerjenosti osi rotacije
		left_w=t.TransformDirection(left);

		v_map_x = Vector3.Project(rb.velocity,forward_w);
		v_map_z = Vector3.Project(rb.velocity,left_w);
		v_scalar_x = -Vector3.Dot(v_map_x,forward_w)*v_map_x.magnitude;
		v_scalar_z = -Vector3.Dot(v_map_z,left_w)*v_map_z.magnitude;

		Debug.DrawLine(t.position,t.position+v_map_x);
		Debug.DrawLine(t.position,t.position+v_map_z);
	}

	float normalize_angle(float inp) {
		// from 0-360 to +-180
		if (inp > 180.0f) {
			inp -= 360.0f;
		}
		if (inp < -180.0f) {
			inp += 360.0f;
		}
		return inp;
	}

	void get_inputs() {
		if (Input.GetKey("up"))
        {
        	desired_value2=velocity_control;
        }
        if (Input.GetKey("down"))
        {
        	desired_value2=-velocity_control;
        }
        if (Input.GetKey("left"))
        {
        	desired_value1=+velocity_control;
        }
        if (Input.GetKey("right"))
        {
        	desired_value1=-velocity_control;
        }
        if (Input.GetKey("w"))
        {
            desired_value5=velocity_control;
        }
        if (Input.GetKey("s"))
        {
            desired_value5=-velocity_control;
        }
        if (Input.GetKey("a"))
        {
        	desired_value6=-20.0f;
        }
        if (Input.GetKey("d"))
        {
        	desired_value6=20.0f;
        }
	}

	void calculate_PIDs() {

		desired_value1=0;
		desired_value2=0;
		desired_value5=0; // sprememba višine
		desired_value6=0; // kot vrtenja

		get_inputs();

		// PID 1 velocity levo desno
		output1 = pid1.Output(imu_velocity.z,desired_value1,dt);

		// PID 2 velocity naprej nazaj
		output2 = pid2.Output(imu_velocity.x,desired_value2,dt);

		desired_value3=output1;
		desired_value4=output2;

		// PID 3 levo desno roll
		output3 = pid3.Output(imu_rotation.x,desired_value3,dt);

		// PID 4 naprej nazaj pitch
		output4 = pid4.Output(-imu_rotation.z,desired_value4,dt);

		// PID 5 thrust (gor dol)
		output5 = pid5.Output(rb.velocity.y,desired_value5,dt);

		// PID 6 yaw
		output6 = pid6.Output(Mathf.Rad2Deg*omega.y,desired_value6,dt);

		F1m=(-output3-output4+output5-output6); // Force magnitude
		F2m=(+output3-output4+output5+output6);
		F3m=(-output3+output4+output5+output6);
		F4m=(+output3+output4+output5-output6);
	}

	void add_forces() {
		F1=t.up.normalized*F1m; // vektorji sile
    	F2=t.up.normalized*F2m;
    	F3=t.up.normalized*F3m;
    	F4=t.up.normalized*F4m;

    	rb.AddForceAtPosition(F1, h1);
		rb.AddForceAtPosition(F2, h2);
		rb.AddForceAtPosition(F3, h3);
		rb.AddForceAtPosition(F4, h4);

		Debug.DrawLine(h1,h1+F1,Color.red); // RDEČE: Vektorji sile potiska
		Debug.DrawLine(h2,h2+F2,Color.red);
		Debug.DrawLine(h3,h3+F3,Color.red);
		Debug.DrawLine(h4,h4+F4,Color.red);

    	F_M_1=left_w.normalized*F1m*0.1f; // vektorji momenta
    	F_M_2=-left_w.normalized*F2m*0.1f;
    	F_M_3=left_w.normalized*F3m*0.1f;
    	F_M_4=-left_w.normalized*F4m*0.1f;

    	rb.AddForceAtPosition(F_M_1, h1);
		rb.AddForceAtPosition(F_M_2, h2);
		rb.AddForceAtPosition(F_M_3, h3);
		rb.AddForceAtPosition(F_M_4, h4);

		Debug.DrawLine(h1,h1+F_M_1,Color.green); //ZELENO: Vektorji momenta
		Debug.DrawLine(h2,h2+F_M_2,Color.green);
		Debug.DrawLine(h3,h3+F_M_3,Color.green);
		Debug.DrawLine(h4,h4+F_M_4,Color.green);
	}



	void add_wind() {
		rb.AddForceAtPosition(wind_vec*wind, transform.position);
		Debug.DrawLine(transform.position,transform.position+wind_vec*wind,Color.green);
	}

	public static float RandomGaussian(float minValue = 0.0f, float maxValue = 1.0f)
	{
	 float u, v, S;

	 do
	 {
	     u = 2.0f * UnityEngine.Random.value - 1.0f;
	     v = 2.0f * UnityEngine.Random.value - 1.0f;
	     S = u * u + v * v;
	 }
	 while (S >= 1.0f);

	 // Standard Normal Distribution
	 float std = u * Mathf.Sqrt(-2.0f * Mathf.Log(S) / S);

	 // Normal Distribution centered between the min and max value
	 // and clamped following the "three-sigma rule"
	 float mean = (minValue + maxValue) / 2.0f;
	 float sigma = (maxValue - mean) / 3.0f;
	 return Mathf.Clamp(std * sigma + mean, minValue, maxValue);
	}
}

public class KalmanFilter {
    
    private float A, H, Q, R, P, x;

    public KalmanFilter(float A, float H, float Q, float R, float initial_P, float initial_x) {
        this.A = A;
        this.H = H;
        this.Q = Q;
        this.R = R;
        this.P = initial_P;
        this.x = initial_x;
    }

    public float Output(float input) {
        // time update - prediction
        x = A * x;
        P = A * P * A + Q;

        // measurement update - correction
        float K = P * H / (H * P * H + R);
        x = x + K * (input - H * x);
        P = (1 - K * H) * P;

        return x;
    }
}

public class PID_regulator {

	private float error_prior1; // PID
	private float integral_prior1;
	private float error1;
	private float actual_value1;
	private float integral1;
	private float derivative1;
	private float output1;
	private float bias1=0.0f;

	private float Kp=5.0f;
	private float Ki=8.0f;
	private float Kd=0f;

	public PID_regulator(float Kp, float Ki, float Kd, float bias1=0.0f) {
		this.Kp=Kp;
		this.Ki=Ki;
		this.Kd=Kd;
		this.bias1=bias1;
	}

	public float Output(float input, float desired_value1, float dt) {
		actual_value1=input;
		error1=desired_value1-actual_value1;
		integral1=integral_prior1+error1*dt;
		derivative1=(error1-error_prior1)/dt;
		output1=(Kp*error1+Ki*integral1+Kd*derivative1+bias1);
		error_prior1=error1;
		integral_prior1=integral1;
		return output1;
	}

}

class Averaging_filter {
	private float[] values;
	private int count;
	private float sum;
	private int num_values;
	private float outp;

	public Averaging_filter(int num_values) {
		this.values = new float[num_values];
		this.count = 0;
		this.num_values = num_values;
	}

	public float Average(float input) {
		if (count >= this.num_values) {
			// shift array to left
			var shifted_array = new float[this.num_values];
			Array.Copy(this.values, 1, shifted_array, 0, this.num_values - 1);
			// add number to array
			shifted_array[num_values-1]=input;
			values=shifted_array;
			sum=0;
			foreach (var item in values)
			{
			   sum += item;
			}
			outp = sum/num_values;
			return outp;
		} else {
			values[count]=input;
			count+=1;
			return input;
		}
	}
}

